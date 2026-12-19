"""Tests of the notices of third parties: which packages are part of the program, and which texts they get."""

import tempfile
import unittest
from pathlib import Path

import notices


def crate(name, source="registry", kind="lib"):
    """A crate as `cargo metadata` lists it."""
    return {"id": name, "name": name, "version": "1.0.0", "license": "MIT", "authors": [], "source": source,
            "manifest_path": f"/crates/{name}/Cargo.toml", "targets": [{"kind": [kind]}]}


def node(name, **dependencies):
    """The dependencies of a crate, each with its kind: None (normal), "build" or "dev"."""
    return {"id": name, "deps": [{"pkg": d, "dep_kinds": [{"kind": k}]} for d, k in dependencies.items()]}


class Reached(unittest.TestCase):
    """The packages that are part of the program."""

    def test_normal_dependencies_count_and_those_of_the_build_do_not(self):
        metadata = {
            "packages": [crate("app", source=None), crate("kernel", source=None), crate("used"), crate("builder"),
                         crate("tester"), crate("derive", kind="proc-macro"), crate("parser")],
            "resolve": {"root": "app", "nodes": [
                node("app", kernel=None, builder="build", tester="dev"), node("kernel", used=None, derive=None),
                node("used"), node("builder"), node("tester"), node("derive", parser=None), node("parser")]},
        }
        self.assertEqual({p.name for p in notices.linked(metadata)}, {"used"})

    def test_an_npm_package_is_the_nearest_one_and_workspace_packages_are_passed(self):
        lock = {"packages": {
            "apps/page": {"dependencies": {"@own/ui": "*"}, "devDependencies": {"bundler": "1"}},
            "node_modules/@own/ui": {"link": True, "resolved": "packages/ui"},
            "packages/ui": {"dependencies": {"view": "1", "@scope/tree": "1"}},
            "node_modules/view": {"version": "1.0.0", "license": "MIT", "dependencies": {"@scope/tree": "2"}},
            "node_modules/view/node_modules/@scope/tree": {"version": "2.0.0", "license": "MIT"},
            "node_modules/@scope/tree": {"version": "1.0.0", "license": "MIT"},
            "node_modules/bundler": {"version": "1.0.0", "license": "MIT"},
        }}
        found = notices.npm_packages(lock, Path("/app"), "apps/page")
        self.assertEqual({p.title() for p in found}, {"view 1.0.0", "@scope/tree 1.0.0", "@scope/tree 2.0.0"})


class Texts(unittest.TestCase):
    """The license texts of a package."""

    def setUp(self):
        """Empty directories for packages, standard texts, additions and adapted code."""
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.standard, self.additions = self.root / "standard", self.root / "additions"
        self.adapted = self.root / "adapted"
        for directory in (self.standard, self.additions, self.adapted):
            directory.mkdir()
        (self.standard / "MIT.txt").write_text("standard MIT")

    def package(self, name, files, license_="MIT", authors=()):
        """A package that ships `files`, by their paths."""
        directory = self.root / name
        directory.mkdir()
        for path, text in files.items():
            (directory / path).parent.mkdir(parents=True, exist_ok=True)
            (directory / path).write_text(text)
        return notices.Package(name, "1.0.0", license_, authors, f"https://example.org/{name}", directory)

    def texts(self, package):
        """The texts of a package with the directories of this test."""
        return notices.texts(package, self.standard, self.additions)

    def test_a_package_gives_its_files_and_those_of_what_it_contains(self):
        package = self.package("a", {"vendor/b/COPYING": "of b", "LICENSE-MIT": "of a", "src/license.rs": "code"})
        self.assertEqual(self.texts(package), ["of a", "of b"])

    def test_a_package_without_a_text_of_its_own_gets_the_standard_text_with_its_authors(self):
        package = self.package("a", {"vendor/b/LICENSE": "of b"}, "Zlib OR MIT", ("Ada",))
        self.assertEqual(self.texts(package), ["Copyright (c) Ada\n\nstandard MIT", "of b"])

    def test_a_package_without_a_text_and_without_a_standard_text_ends_the_tool(self):
        with self.assertRaisesRegex(SystemExit, "a 1.0.0 ships no license text"):
            self.texts(self.package("a", {}, "Zlib"))

    def test_an_addition_follows_the_texts_of_its_package(self):
        (self.additions / "a.txt").write_text("of a library in a")
        self.assertEqual(self.texts(self.package("a", {"LICENSE": "of a"})), ["of a", "of a library in a"])

    def test_a_text_two_packages_share_is_listed_once_for_both(self):
        packages = {self.package("b", {"LICENSE": "the  same\ntext"}),
                    self.package("a", {"LICENSE": "the same text\n"})}
        contents = notices.render(packages, self.standard, self.additions, self.adapted)
        self.assertEqual(contents.count("License text of"), 1)
        self.assertIn("License text of a 1.0.0, b 1.0.0\n", contents)
        self.assertIn("https://example.org/a\nb 1.0.0\n    MIT\n", contents)

    def test_the_notices_of_adapted_code_follow_the_texts_of_the_packages_by_name(self):
        (self.adapted / "noise.txt").write_text("noise of Ada\n")
        (self.adapted / "hash.txt").write_text("hash of Ada\n")
        contents = notices.render({self.package("a", {"LICENSE": "of a"})}, self.standard, self.additions, self.adapted)
        places = [contents.index(t) for t in ("License text of a 1.0.0\n", "Adapted code: hash\n", "hash of Ada",
                                              "Adapted code: noise\n", "noise of Ada")]
        self.assertEqual(places, sorted(places))


if __name__ == "__main__":
    unittest.main()
