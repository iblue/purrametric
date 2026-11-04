//! The real library CLI and its worker processes must share the selected manifest, archive roots and source data.

use std::fs::{self, File};
use std::io::Write;
use std::path::Path;
use std::process::Command;

use sha2::{Digest, Sha256};

fn archive(path: &Path, name: &str, bytes: &[u8]) {
    let mut writer = zip::ZipWriter::new(File::create(path).expect("creates archive"));
    writer
        .start_file(name, zip::write::SimpleFileOptions::default())
        .expect("entry");
    writer.write_all(bytes).expect("content");
    writer.finish().expect("archive complete");
}

fn hash(path: &Path) -> String {
    Sha256::digest(fs::read(path).expect("input file"))
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect()
}

#[test]
fn a_custom_manifest_reaches_every_worker_and_keeps_its_results_separate() {
    let data = std::env::temp_dir().join(format!("pm-library-cli-{}", std::process::id()));
    let _ = fs::remove_dir_all(&data);
    fs::create_dir_all(&data).expect("temporary directory");
    let program = br#"precondition{}{
        var sketch = newSketch(context, id + "F0", {"sketchPlane":qUnion([qCreatedBy(makeId("Top.planeOp"),FACE)])});
        skLineSegment(sketch,"E0",{"start":v(0,0)*mm,"end":v(20,0)*mm});
        skLineSegment(sketch,"E1",{"start":v(20,0)*mm,"end":v(20,10)*mm});
        skLineSegment(sketch,"E2",{"start":v(20,10)*mm,"end":v(0,10)*mm});
        skLineSegment(sketch,"E3",{"start":v(0,10)*mm,"end":v(0,0)*mm});
        skSolve(sketch);
        extrude(context,id + "F1",{"entities":qUnion([qSketchRegion(id + "F0",false)]),"depth":5*mm});
    }"#;
    archive(&data.join("programs.zip"), "programs/0000/00000001.txt", program);
    archive(
        &data.join("references.zip"),
        "original/0000/00000001.step",
        include_bytes!("../testdata/box-20x10x5.step"),
    );
    archive(
        &data.join("sources.zip"),
        "metadata/0000/00000001.json",
        br#"{"sketches":[]}"#,
    );
    fs::write(data.join("unique.json"), br#"["00000001"]"#).expect("identifiers");
    let manifest = data.join("audit.toml");
    let contents = format!(
        r#"dataset = "fixture/library"
revision = "fixed"
[programs]
path = "programs.zip"
root = "programs"
sha256 = "{}"
[references]
path = "references.zip"
root = "original"
sha256 = "{}"
[unique]
path = "unique.json"
sha256 = "{}"
[sketches]
path = "sources.zip"
root = "metadata"
sha256 = "{}"
"#,
        hash(&data.join("programs.zip")),
        hash(&data.join("references.zip")),
        hash(&data.join("unique.json")),
        hash(&data.join("sources.zip"))
    );
    fs::write(&manifest, contents).expect("manifest");
    let run = |out: Option<&Path>| {
        let mut command = Command::new(env!("CARGO_BIN_EXE_pm-testing"));
        command
            .args(["library", "run", "--data"])
            .arg(&data)
            .arg("--manifest")
            .arg(&manifest)
            .args(["--jobs", "2"]);
        if let Some(out) = out {
            command.arg("--out").arg(out);
        }
        let result = command.output().expect("CLI runs");
        assert!(result.status.success(), "{}", String::from_utf8_lossy(&result.stderr));
    };
    run(None);
    let result_path = data.join("results/0000.json");
    let original = fs::read(&result_path).expect("the custom manifest's directory holds its results");
    let rows: serde_json::Value = serde_json::from_slice(&original).expect("result JSON");
    assert_eq!(rows[0]["outcome"], "Correct", "the worker must use the custom archives");
    assert!(data.join("report.md").is_file());
    archive(&data.join("sources.zip"), "metadata/0000/00000001.json", b"not JSON");
    let other = data.join("other-audit");
    run(Some(&other));
    let rows: serde_json::Value =
        serde_json::from_slice(&fs::read(other.join("results/0000.json")).expect("explicit output"))
            .expect("result JSON");
    assert_eq!(rows[0]["outcome"], "TranslationFailed");
    assert!(
        rows[0]["reason"]
            .as_str()
            .expect("reason")
            .starts_with("invalid sketch metadata")
    );
    assert_eq!(fs::read(&result_path).expect("the first audit remains"), original);
    let _ = fs::remove_dir_all(&data);
}
