use std::path::PathBuf;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let protoc = protoc_bin_vendored::protoc_bin_path()?;
    std::env::set_var("PROTOC", protoc);

    let proto_root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../proto");
    let capture_proto = proto_root.join("pcv/v2/capture.proto");

    println!("cargo:rerun-if-changed={}", capture_proto.display());

    let mut config = prost_build::Config::new();
    config.bytes(["."]);
    config.compile_protos(&[capture_proto], &[proto_root])?;
    Ok(())
}
