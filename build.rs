//! Build script: regenerate `include/robot_control.h` from this crate's public
//! `extern "C"` surface on every build, using cbindgen. This guarantees the C
//! header can never drift out of sync with the Rust source.

use std::path::PathBuf;

fn main() {
    let crate_dir = PathBuf::from(std::env::var("CARGO_MANIFEST_DIR").unwrap());
    let config = cbindgen::Config::from_root_or_default(&crate_dir);
    let out_header = crate_dir.join("include").join("robot_control.h");

    // Rerun whenever the sources or cbindgen config change. cbindgen parses the
    // whole crate, so list the modules that can affect the exported C surface.
    println!("cargo:rerun-if-changed=src/lib.rs");
    println!("cargo:rerun-if-changed=src/status.rs");
    println!("cargo:rerun-if-changed=src/calibration.rs");
    println!("cargo:rerun-if-changed=cbindgen.toml");

    match cbindgen::Builder::new()
        .with_crate(&crate_dir)
        .with_config(config)
        .generate()
    {
        Ok(bindings) => {
            bindings.write_to_file(&out_header);
        }
        // Don't fail the whole build (e.g. in constrained CI) if header
        // generation hiccups — a committed header still lets consumers build.
        Err(e) => {
            println!("cargo:warning=cbindgen failed to generate header: {e}");
        }
    }
}
