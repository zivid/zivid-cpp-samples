use std::env;
use std::path::PathBuf;

fn main() {
    println!("cargo:rerun-if-env-changed=ZIVID_CAPI_LIB_DIR");
    let library_dir = env::var_os("ZIVID_CAPI_LIB_DIR").map(PathBuf::from).expect(
        "ZIVID_CAPI_LIB_DIR must point to the CMake build folder containing the ZividCoreCAPI library",
    );
    assert!(
        library_dir.is_dir(),
        "ZIVID_CAPI_LIB_DIR is not a directory: {}",
        library_dir.display()
    );
    println!("cargo:rustc-link-search=native={}", library_dir.display());
    println!("cargo:rustc-link-lib=dylib=ZividCoreCAPI");
    if env::var("CARGO_CFG_TARGET_OS").as_deref() != Ok("windows") {
        println!("cargo:rustc-link-arg=-Wl,-rpath,{}", library_dir.display());
    }
}
