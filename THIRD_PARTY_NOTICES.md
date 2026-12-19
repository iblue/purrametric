# Third-party notices

Material in this repository that others made, and its licenses. The [license of Purrametric](LICENSE) does not cover it.

## Fonts

The fonts in `app/public/fonts` are unchanged copies. Their authors and licenses (Apache License 2.0, SIL Open Font License 1.1) are listed in [app/public/fonts/README.md](app/public/fonts/README.md), the license texts are in `app/public/fonts/licenses`.

## CADFS

Some test data is taken from or derived from the dataset [CADFS](https://huggingface.co/datasets/VladPyatov/CADFS) ("CADFS: A Big CAD Program Dataset and Framework for Computer-Aided Design with Large Language Models", [arXiv:2605.01925](https://arxiv.org/abs/2605.01925)), published by VladPyatov under the [Creative Commons Attribution 4.0 International License](https://creativecommons.org/licenses/by/4.0/):

- the part tests in `kernel/parts` whose file name or description names a library part and its number: models of the dataset, translated into the part format of this project and in part reduced or changed;
- the geometry in tests of the crates in `kernel/crates` that name a library part;
- the measurements of the dataset's models in `kernel/library`.

The dataset itself is not in this repository.

## Gridfinity bin

The STEP file `box-2-2-3.step`, a storage bin for the [Gridfinity](https://gridfinity.xyz/) system, was made with the [Gridfinity Generator](https://gridfinitygenerator.com/) of Flinck Technologies AB. It is embedded in two part tests in `kernel/parts/bugs`:

- `report-173017-the-end-of-a-fill-between-the-feet-of-an-imported-bin-moved-along-its-channel`
- `report-180125-the-floor-of-a-compartment-of-an-imported-bin-raised-past-its-walls`

## Gradient noise

The function `noiseWithGradient` in `app/packages/viewer/src/render/shaders/looks.ts` is adapted from the function `noised` in the [article on gradient noise](https://iquilezles.org/articles/gradientnoise/) by Inigo Quilez, whose code snippets are under the MIT License (the packages of the desktop app carry this notice from `tools/notices/adapted`):

> Copyright (c) Inigo Quilez
>
> Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions:
>
> The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.
>
> THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

## Dependencies

The Rust crates and npm packages the project uses are not in this repository. Cargo and npm download them, each under its own license. The exact versions are in the `Cargo.lock` files and in `app/package-lock.json`. The packages of the desktop app contain them, so they carry their license texts (`tools/notices.py`).
