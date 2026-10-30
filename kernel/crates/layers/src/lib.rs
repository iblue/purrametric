//! The check of the layers: every crate of the kernel depends only on the crates `kernel/layers.toml` allows it,
//! which are the crates below it. A layer only knows the layers below it, never one above.
//!
//! The crate has no code of its own, only the test, so that `cargo test --workspace` runs it with every other test.

#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

#[cfg(test)]
mod tests {
    use std::collections::{BTreeMap, BTreeSet};
    use std::fs;
    use std::path::{Path, PathBuf};

    use toml::{Table, Value};

    /// The prefix of the package names of the kernel's crates: crate `<name>` in `kernel/crates/<name>` is the
    /// package `pm-<name>`.
    const PREFIX: &str = "pm-";

    /// The sections of a manifest that list dependencies, at the top level and under `[target.'…']`.
    const SECTIONS: [&str; 3] = ["dependencies", "dev-dependencies", "build-dependencies"];

    fn kernel() -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
    }

    fn read_toml(path: &Path) -> Table {
        let text = fs::read_to_string(path).unwrap_or_else(|e| panic!("cannot read {}: {e}", path.display()));
        text.parse::<Table>()
            .unwrap_or_else(|e| panic!("cannot parse {}: {e}", path.display()))
    }

    /// The table of layers: crate → crates it may depend on directly.
    fn layers() -> BTreeMap<String, BTreeSet<String>> {
        let table = read_toml(&kernel().join("layers.toml"));
        let crates = table
            .get("crates")
            .and_then(Value::as_table)
            .expect("layers.toml has a table [crates]");
        crates
            .iter()
            .map(|(name, allowed)| {
                let allowed = allowed
                    .as_array()
                    .unwrap_or_else(|| panic!("the entry of {name} is an array"));
                let allowed = allowed
                    .iter()
                    .map(|a| {
                        a.as_str()
                            .unwrap_or_else(|| panic!("{name} allows only names"))
                            .to_string()
                    })
                    .collect();
                (name.clone(), allowed)
            })
            .collect()
    }

    /// The crates of the kernel: the directories under `kernel/crates` with a manifest, sorted.
    fn crate_dirs() -> Vec<(String, PathBuf)> {
        let dir = kernel().join("crates");
        let mut crates: Vec<(String, PathBuf)> = fs::read_dir(&dir)
            .unwrap_or_else(|e| panic!("cannot list {}: {e}", dir.display()))
            .filter_map(|entry| entry.ok().map(|e| e.path()))
            .filter(|path| path.join("Cargo.toml").is_file())
            .filter_map(|path| Some((path.file_name()?.to_str()?.to_string(), path)))
            .collect();
        crates.sort();
        crates
    }

    /// The kernel crates a manifest depends on, by crate name, in every dependency section, renamed ones by their
    /// package.
    fn kernel_dependencies(manifest: &Table) -> BTreeSet<String> {
        let mut tables: Vec<&Table> = SECTIONS.iter().filter_map(|s| manifest.get(*s)?.as_table()).collect();
        if let Some(targets) = manifest.get("target").and_then(Value::as_table) {
            for target in targets.values().filter_map(Value::as_table) {
                tables.extend(SECTIONS.iter().filter_map(|s| target.get(*s)?.as_table()));
            }
        }
        tables
            .into_iter()
            .flat_map(|t| t.iter())
            .map(|(key, value)| value.get("package").and_then(Value::as_str).unwrap_or(key))
            .filter_map(|package| package.strip_prefix(PREFIX).map(str::to_string))
            .collect()
    }

    #[test]
    fn every_crate_depends_only_on_the_crates_below_it() {
        let layers = layers();
        let mut violations = Vec::new();
        for (name, path) in crate_dirs() {
            let Some(allowed) = layers.get(&name) else {
                violations.push(format!("crate {name} is missing in layers.toml"));
                continue;
            };
            let manifest = read_toml(&path.join("Cargo.toml"));
            let package = manifest
                .get("package")
                .and_then(|p| p.get("name"))
                .and_then(Value::as_str);
            if package != Some(&format!("{PREFIX}{name}")) {
                violations.push(format!(
                    "crate {name} must be the package {PREFIX}{name}, not {package:?}"
                ));
            }
            for dependency in kernel_dependencies(&manifest) {
                if !allowed.contains(&dependency) {
                    violations.push(format!(
                        "crate {name} depends on {dependency}, which layers.toml does not allow"
                    ));
                }
            }
        }
        assert!(violations.is_empty(), "{}", violations.join("\n"));
    }

    #[test]
    fn the_table_is_a_hierarchy() {
        let layers = layers();
        for (name, allowed) in &layers {
            for a in allowed {
                assert!(layers.contains_key(a), "{name} allows {a}, which is not in layers.toml");
            }
        }
        // Repeatedly remove the crates that allow nothing left; a cycle leaves crates behind.
        let mut remaining = layers.clone();
        while !remaining.is_empty() {
            let free: Vec<String> = remaining
                .iter()
                .filter(|(_, allowed)| allowed.iter().all(|a| !remaining.contains_key(a)))
                .map(|(n, _)| n.clone())
                .collect();
            assert!(
                !free.is_empty(),
                "layers.toml has a cycle among {:?}",
                remaining.keys().collect::<Vec<_>>()
            );
            for n in free {
                remaining.remove(&n);
            }
        }
    }

    #[test]
    fn dependencies_are_found_in_every_section() {
        let manifest: Table = r#"
            [dependencies]
            pm-a = { path = "../a" }
            serde = "1"
            [dev-dependencies]
            pm-b = { path = "../b" }
            [target.'cfg(unix)'.dependencies]
            renamed = { package = "pm-c", path = "../c" }
        "#
        .parse()
        .expect("a valid manifest");
        let expected: BTreeSet<String> = ["a", "b", "c"].iter().map(|s| s.to_string()).collect();
        assert_eq!(kernel_dependencies(&manifest), expected);
    }
}
