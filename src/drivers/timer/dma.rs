use core::{
    cell::UnsafeCell,
    sync::atomic::{AtomicBool, AtomicUsize, Ordering, compiler_fence},
};

use ch32_hal::{
    self as hal, Peri,
    interrupt::InterruptExt,
    pac::{
        self,
        timer::vals::{Cms, Dir, Urs},
    },
    peripherals,
    timer::low_level::Timer,
};
use qingke_rt::interrupt;

use super::matrix::{self, BIT_PLANES, CFG_REGS, Matrix};

// 1-row-at-a-time 4-channel TIM1 DMA Binary Angle Modulation.
// We'd like to use the Timers Capture & Compare channels, but the ch32x035
// doesn't support OD outputs, so we can't use it for charlieplexing.
// Instead we use the DMA to rewrite the CFG registers based on a timer.
// To have highly predictable write traffic, we use binay angle momentum.
// There is one CFG update per bit plane. Each plane lasts twice as long
// as the preceding plane.
// The Timer triggers:
// - The 3 DMA channels for the 3 CFG registers
// - The DMA channel to load the new timer value
pub static MATRIX_DMA: MatrixDma = MatrixDma::new();

/// ATRLR reload values for the bit-plane, written by the DMA at
/// CNT = 1 of each plane. Plane Zero is not included.
static ATRLR_RELOAD: [u16; BIT_PLANES - 1] = [
    (MatrixDma::BASE_CYCLES << 1) - 1,
    (MatrixDma::BASE_CYCLES << 2) - 1,
    (MatrixDma::BASE_CYCLES << 3) - 1,
    (MatrixDma::BASE_CYCLES << 4) - 1,
    (MatrixDma::BASE_CYCLES << 5) - 1,
    (MatrixDma::BASE_CYCLES << 6) - 1,
    (MatrixDma::BASE_CYCLES << 7) - 1,
    (MatrixDma::BASE_CYCLES << 8) - 1,
    (MatrixDma::BASE_CYCLES << 9) - 1,
    (MatrixDma::BASE_CYCLES << 10) - 1,
];

pub struct MatrixDma {
    // Ping-pong DMA tables for CFGR
    bufs: UnsafeCell<[[[u32; BIT_PLANES]; CFG_REGS]; 2]>,
    cur: AtomicUsize,
    row: AtomicUsize,
    last_plane_armed: AtomicBool,
}

unsafe impl Sync for MatrixDma {}

#[interrupt]
fn TIM1_UP() {
    MATRIX_DMA.on_tim1_up();
}

impl MatrixDma {
    const BASE_CYCLES: u16 = 32;

    pub const fn new() -> Self {
        Self {
            bufs: UnsafeCell::new([[[0; BIT_PLANES]; CFG_REGS]; 2]),
            cur: AtomicUsize::new(0),
            row: AtomicUsize::new(0),
            last_plane_armed: AtomicBool::new(false),
        }
    }

    fn cfg_dma(ch_idx: usize, dst: u32, src: u32, len: u16, bits32: bool) {
        let ch = pac::DMA1.ch(ch_idx);
        ch.cr().write(|w| w.set_en(false));
        ch.par().write_value(dst);
        ch.mar().write_value(src);
        ch.ndtr().write(|w| w.set_ndt(len));
        let size = if bits32 {
            pac::dma::vals::Size::BITS32
        } else {
            pac::dma::vals::Size::BITS16
        };
        compiler_fence(Ordering::Release);
        ch.cr().write(|w| {
            w.set_psize(size);
            w.set_msize(size);
            w.set_minc(true);
            w.set_dir(pac::dma::vals::Dir::FROMMEMORY);
            w.set_en(true);
        });
    }

    fn start_row(&self, row: usize) {
        // Alright, now stop the timer while we update everything
        pac::TIM1.ctlr1().modify(|w| w.set_cen(false));
        pac::TIM1.dmaintenr().write(|_| ());

        // Write dead-time float first, then update BSHR so old columns never see the new row high.
        Matrix::float_all_leds();
        Matrix::set_row_bshr(row);

        let (pa0, pa_tail, pb_lo, pb_hi) = unsafe {
            let bufs = &(*self.bufs.get())[self.cur.load(Ordering::Relaxed)];
            (
                bufs[0][0],
                bufs[0].as_ptr().add(1) as u32,
                bufs[1].as_ptr() as u32,
                bufs[2].as_ptr() as u32,
            )
        };
        self.last_plane_armed.store(false, Ordering::Relaxed);

        pac::TIM1.atrlr().write_value(Self::BASE_CYCLES - 1);
        pac::TIM1.swevgr().write(|w| w.set_ug(true));
        pac::TIM1.cnt().write_value(0);
        pac::TIM1.intfr().write(|_| ());
        pac::DMA1.ifcr().write(|w| {
            w.set_gif(1, true);
            w.set_gif(3, true);
            w.set_gif(4, true);
            w.set_gif(5, true);
        });

        // (dma_ch_idx, periph_dst, mem_src, count, bits32)
        for (ch, dst, src, len, bits32) in [
            (
                4,
                pac::GPIOA.cfglr().as_ptr() as u32,
                pa_tail,
                (BIT_PLANES - 1) as u16,
                true,
            ), // CH5: TIM1_UP -> bits 1..=7
            (
                1,
                pac::GPIOB.cfglr().as_ptr() as u32,
                pb_lo,
                BIT_PLANES as u16,
                true,
            ), // CH2: TIM1_CH1 -> bits 0..=7
            (
                3,
                pac::GPIOB.cfghr().as_ptr() as u32,
                pb_hi,
                BIT_PLANES as u16,
                true,
            ), // CH4: TIM1_CH4 -> bits 0..=7
            (
                5,
                pac::TIM1.atrlr().as_ptr() as u32,
                ATRLR_RELOAD.as_ptr() as u32,
                (BIT_PLANES - 1) as u16,
                false,
            ), // CH6: TIM1_CH3 -> ATRLR
        ] {
            Self::cfg_dma(ch, dst, src, len, bits32);
        }

        pac::TIM1.dmaintenr().write(|w| {
            w.set_uie(true);
            w.set_ude(true);
            w.set_ccde(0, true); // CH1
            w.set_ccde(2, true); // CH3
            w.set_ccde(3, true); // CH4
        });
        pac::TIM1.ctlr1().write(|w| {
            w.set_arpe(true);
            w.set_dir(Dir::UP);
            w.set_cms(Cms::EDGEALIGNED);
            w.set_urs(Urs::COUNTERONLY);
            w.set_cen(true);
        });
        // Apply PA together with the rest
        while pac::TIM1.cnt().read() < 1 {}
        pac::GPIOA.cfglr().write_value(pac::gpio::regs::Cfglr(pa0));
    }

    fn on_tim1_up(&self) {
        if pac::TIM1.intfr().read().uif() {
            pac::TIM1.intfr().modify(|w| w.set_uif(false));
            // UP at each plane end ⇒ this ISR (+ CH5 writes the next
            // GPIOA.CFGLR). Immediately, CH2/CH4/CH6 write its GPIOB regs + the
            // next ATRLR reload. ISR entry takes a bit, so those writes are
            // done before we read NDTR below: CH4's NDTR reads 0 already at the
            // UP ending the penultimate plane, one plane before the row ends. Continuing there
            // there would cut the last plane short, so we wait:
            // 1. NDTR != 0 ⇒ still ongoing
            // 2. first NDTR == 0 ⇒ end of the penultimate plane; arm, wait one more interrupt
            // (at the end of the last plane), then advance
            if pac::DMA1.ch(3).ndtr().read().ndt() != 0 {
                return;
            }
            if !self.last_plane_armed.load(Ordering::Relaxed) {
                self.last_plane_armed.store(true, Ordering::Relaxed);
                let cur = self.cur.load(Ordering::Relaxed);
                let next_row = (self.row.load(Ordering::Relaxed) + 1) % matrix::ROWS;
                unsafe {
                    Matrix::build_row_dma(next_row, &mut (*self.bufs.get())[1 - cur]);
                }
                return;
            }
            let r = self.row.load(Ordering::Relaxed) + 1;
            let next = if r < matrix::ROWS { r } else { 0 };
            self.row.store(next, Ordering::Relaxed);
            self.cur
                .store(1 - self.cur.load(Ordering::Relaxed), Ordering::Relaxed);
            self.start_row(next);
        }
    }

    pub fn init(&self, led: matrix::Pins<'static>, tim1: Peri<'static, peripherals::TIM1>) {
        core::mem::forget(led);
        Matrix::snapshot_base_gpio();

        pac::RCC.ahbpcenr().modify(|w| w.set_dma1en(true));
        let tim1 = Timer::new(tim1);
        // We only use the channels to trigger the DMA
        tim1.regs_advanced().ccer().write(|_| ());
        tim1.regs_basic().psc().write_value(0);
        tim1.regs_advanced().chcvr(0).write_value(1); // TIM_CH1 -> DMA_CH2 (GPIOB.CFGLR)
        tim1.regs_advanced().chcvr(2).write_value(1); // TIM_CH3 -> DMA_CH6 (TIM1.ATRLR)
        tim1.regs_advanced().chcvr(3).write_value(1); // TIM_CH4 -> DMA_CH4 (GPIOB.CFGHR)
        core::mem::forget(tim1);

        // Below PIOC/USBPD as USBPD timing for turnaround is quite tight
        hal::interrupt::TIM1_UP.set_priority(hal::interrupt::Priority::P4);
        unsafe {
            hal::interrupt::TIM1_UP.enable();
        }
        unsafe {
            Matrix::build_row_dma(0, &mut (*self.bufs.get())[0]);
        }
        self.start_row(0);
    }
}
