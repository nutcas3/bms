fn main() {
    let target = std::env::var("TARGET").unwrap_or_default();
    if target == "thumbv7em-none-eabihf" || target == "thumbv7em-none-eabi" {
        println!("cargo:rustc-link-arg-bins=--nmagic");
        println!("cargo:rustc-link-arg-bins=-Tlink.x");
        println!("cargo:rustc-link-arg-bins=-Tdefmt.x");
        // The crate-local memory.x (relocated behind the bootloader) must
        // resolve before any other copy on the linker search path.
        let crate_root = std::env::var("CARGO_MANIFEST_DIR").unwrap();
        println!("cargo:rustc-link-search={crate_root}");
        println!("cargo:rerun-if-changed=memory.x");
    }
}
