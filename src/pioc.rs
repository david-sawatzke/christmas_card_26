use ch32_hal::pac::pioc::Pioc as PiocPeriph;
use core::ptr;

pub struct Pioc {
    pub periph: PiocPeriph,
}

impl Pioc {
    pub fn configure(&mut self) {
        // First, let's load the program
        self.load_program();
        // TODO enable the corresponding interrupt()?
        // Next, start the pioc
        self.start_pioc();
    }
    pub fn load_program(&self) {
        let prog = include_bytes!("../pioc/nfc.bin");
        let mut addr = 0x20004000 as usize as *mut u8;
        for b in prog {
            // NOTE this could be more efficient by performing 32 bit writes
            unsafe { ptr::write_volatile(addr, *b) };
            addr = addr.wrapping_add(1);
        }
    }

    /// Take from reset (taking over the SRAM) and take over the IO
    pub fn start_pioc(&self) {
        self.periph.sys_cfg().modify(|w| {
            w.set_clk_gate(true);
            w.set_io_en0(true);
            w.set_io_en1(true)
        });
    }

    pub fn stop_pioc(&self) {
        // Stop
        self.periph.sys_cfg().modify(|w| w.set_clk_gate(false));
    }

    pub fn load_data_into_pioc(&mut self, data: &[u8]) {
        if data.len() > 256 {
            return;
        }

        self.stop_pioc();
        // NOTE data access is only possible after stopping the PIOC
        let mut addr = (0x20005000 - 256) as usize as *mut u8;
        for b in data {
            // NOTE this could be more efficient by performing 32 bit writes
            unsafe { ptr::write_volatile(addr, *b) };
            addr = addr.wrapping_add(1);
        }
        self.start_pioc();
    }
    /// Should only be used when PIOC requests it (via interrupt)
    pub fn read_dat(&mut self) -> u8 {
        // Make sure some data is available
        assert!(self.periph.sys_cfg().read().data_sw_mr());
        self.periph.ctrl_wr().read()
    }
}
