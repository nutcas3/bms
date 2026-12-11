fn main() {
    let target = std::env::var("TARGET").unwrap_or_default();
    if target == "thumbv7em-none-eabihf" || target == "thumbv7em-none-eabi" {
        println!("cargo:rustc-link-arg-bins=--nmagic");
        println!("cargo:rustc-link-arg-bins=-Tlink.x");
        println!("cargo:rustc-link-arg-bins=-Tdefmt.x");
    }
}
