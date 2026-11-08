use std::process::Command;

fn main() {
    println!("cargo:rustc-link-arg-bins=--nmagic");
    println!("cargo:rustc-link-arg-bins=-Tlink.x");
    // println!("cargo:rustc-link-arg-bins=-Tdefmt.x");

    println!("cargo:rerun-if-changed=pioc/nfc.asm");
    println!("cargo:rerun-if-changed=pioc/pioc_ruleset.asm");
    println!("cargo:rerun-if-changed=pioc/CHRISC8B.asm");

    let output = Command::new("customasm")
        .args(["pioc/nfc.asm", "-f", "binary", "-o", "pioc/nfc.bin"])
        .output()
        .expect("failed to execute customasm");
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    if !output.status.success() || stdout.contains("error:") || stderr.contains("error:") {
        panic!(
            "customasm failed (status={}):\n{}\n{}",
            output.status, stdout, stderr
        );
    }
}
