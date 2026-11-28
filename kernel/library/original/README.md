# CADFS: original models

This audit uses the original circle directions from the sketch metadata and the original STEP files. It is a separate comparison next to the prepared audit in the parent directory. Both use the same dataset revision and the same 10,000 IDs. The different references are not swapped against each other to get a match.

```sh
# In the directory kernel/:
target/release/pm-testing library verify --data <data> --manifest library/original/manifest.toml
target/release/pm-testing library run --data <data> --manifest library/original/manifest.toml --limit 10000 --jobs 16
```

The preparation changed the meaning of queries in some cases: a circle is reconstructed without its original direction, but its old query sense is kept. For `00693364` the prepared STEP file has only one hole; the original model has two. Restoring the directions builds the original geometry correctly. Missing and contradictory directions are not guessed from entity names, suffixes or the desired Boolean operation; the affected query is cleanly rejected.

For overlapping sketch entities, too, the prepared references sometimes have a different region selection. Every source of a shared boundary can name it; the representative curve of the arrangement is not selection information. The general correction of this assignment makes 58 additional models correct in the original audit, among them the closed plate of `00036976`. Three models that were correct before are now rejected because of ambiguous imprint queries. The drop of 64 correct models in the prepared audit is reported separately: for 52 the original reference confirms the corrected geometry, the rest stay open or are rejected. Details are in the [analysis](../analysis-2026-11-04.md).

Other differences stay visible: the original STEP files contain additional representations the import does not support; in addition, prepared programs do not consistently match the original models. The fillet corner addition can also produce a different geometry than a historical reference: the eight spherical corners of the fully filleted cube are checked analytically, independent of the reference, and over all 924 splits into two groups of six edges. For example, the original reference of `00277926` still contains the sharp mitres, while the prepared reference matches the eight round corners.

[report.md](report.md) and [results/](results/) document the results of this audit. The number of `Correct` is not directly comparable with the prepared audit because of different input data and references.
