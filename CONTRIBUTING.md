# Contributing

We welcome contributions to Valhalla. If you would like to report an issue, or even better fix an existing one, please use the [Valhalla issue tracker](https://github.com/valhalla/valhalla/issues) on GitHub.

There are many ways to make meaningful contributions to the project:

- file issues & bugs with **clear and easily reproducible instructions**
- contribute bug fixes
- contribute feature implementations, for larger features/changes its best to **open an issue asking for feedback before starting implementation**
- improve translations by editing the [gettext `.po` files](https://github.com/valhalla/valhalla/tree/master/locales), e.g. with [Poedit](https://poedit.net/)

## Generative AI usage

We accept AI usage for Valhalla and its related projects, but require the following guidelines to be followed:

### Code 

We think it is absolutely necessary for the contributor to understand submitted code changes, and to verify that the proposed code changes work as intended before submitting a pull request. Besides that, please read the changes your LLM made and reflect for a minute before submitting: would a human have made similar code changes? Do the patterns and naming conventions used follow human logic? 

Also, please comment on any non self-explanatory changes _inline_ instead of the PR description. 

### Issue and descriptions 

These _have_ to be written by you, a human. We would like to know what motivated you to open the issue/PR. You are allowed to include LLM generated output alongside it, but put it in a collapsible `<details></details>` section so that we can focus on the human part of the conversation. 

### Violating these guidelines 

If we think you violated any of these guidelines, we may close your issue/PR without warning. Repeated offenders may be blocked from the Valhalla organization. 

## Code contributions

> First time? Read [Contributing to a project](https://docs.github.com/en/get-started/exploring-projects-on-github/contributing-to-a-project).

We appreciate the community picking up and fixing bugs or even implementing new features. There are a few things to follow/be aware of when working on Valhalla:

- we currently use the C++20 standard
- we use [`pre-commit`](https://pre-commit.com/) to make sure commits are formatted & linted: run `./scripts/format.sh` once and it'll be installed
- [`clang-format`](https://clang.llvm.org/docs/ClangFormat.html)/[`clang-tidy`](https://clang.llvm.org/extra/clang-tidy/) is used to format/lint the C++ code, [`black`](https://black.readthedocs.io/en/stable/index.html) & [`flake8`](https://flake8.pycqa.org/en/latest/) format/lint Python code
- [`ASan`](https://clang.llvm.org/docs/AddressSanitizer.html) is run in CI, but without its integrated leak sanitizer due to platform issues
- we ask for unit tests to demonstrate a working bug fix or feature implementation, please feel free to ask us for instructions in the PR
- **don't force-push** once you got the first review; this will make it easier for reviewers to track how their change requests are being addressed

Before opening a PR we'd ask you to format & lint the code:

```bash
# installs the pre-commit hook
./scripts/format.sh
pre-commit run --all-files

# optionally run clang-tidy
# needs the compile_commands.json, we have to rebuild Valhalla
cmake -B build -DCMAKE_EXPORT_COMPILE_COMMANDS=On && make -C build
./scripts/clang-tidy-only-diff.sh

# optionally run with ASan
cmake -B build -DENABLE_ADDRESS_SANITIZER=ON -DCMAKE_BUILD_TYPE=Debug && make -C build
# if the leak sanitizer is problematic, you can disable it with
export ASAN_OPTIONS=detect_leaks=0
```

### Unit/integration Tests

We highly encourage running and updating the tests to make sure no regressions have been made. We use the [GoogleTest](https://google.github.io/googletest/) suite and also created our own test framework called "gurka" (the Norsk counterpart to OSRM's "cucumber"), to easily test custom-built maps. Check out more information in the [test docs](https://github.com/valhalla/valhalla/blob/master/docs/docs/contributing/gurka.md).

To build and run all tests:

```bash
make check -j$(nproc)
```

To run an individual test, first move into the `./build` directory (lots of paths in the tests are relative):

```bash
cd build
make run-<test name>
```

Coverage reports are automatically generated using `codecov` for each pull request, but you can also build them locally by passing `-DENABLE_COVERAGE=On` and running `make coverage`.

### Performance tests

This will mostly be performed by the maintainers before we merge PRs which could have a significant impact on performance or quality.

Workflow:

1. Take a giant file with routes (> 10K).
1. Spin up the service.
1. Run the requests with `./run_route_scripts/run_with_server.py`.

We can alter the logic for the requests inside that script, depending on what we want to test:

```bash
./run_route_scripts/run_with_server.py \
    --test-file 'auto.txt' \
    --url 'http://localhost:8002/route' \
    --concurrency 20 \
    --format 'csv'
```

### Compiler tests

We add a placeholder CMake project at [`test/compiler_checks`](https://github.com/valhalla/valhalla/blob/master/test/compiler_checks), which can be used to make assertions about non-standard behavior to be able to quickly judge compatibility across a range of compilers.

To use this, add your executable(s) code, they will be picked up automatically by CMake. Then push to a branch and use the manual trigger of the `check_compilers.yml` GHA workflow to run it.

## Translation contributions

Valhalla currently supports almost 30 languages with > 95% translation coverage. If you find that Valhalla's output instructions are not supported or not optimal in your favorite language, it'd be great if you took the time to contribute improvements. Translations are plain gettext `.po` files in [`locales/`](https://github.com/valhalla/valhalla/tree/master/locales) — edit your language's file with e.g. [Poedit](https://poedit.net/) and open a PR.

You can find more information in the [dedicated doc](https://github.com/valhalla/valhalla/blob/master/docs/docs/contributing/locales.md).

## Documentation contributions

Valhalla uses [Material for MkDocs](https://squidfunk.github.io/mkdocs-material/) to create project documentation. All relevant files are in the `docs/` directory.

Additionally, some pages are made to be shown on GitHub (`README.md`, `CONTRIBUTING.md`, etc). See [About writing and formatting on GitHub](https://docs.github.com/en/get-started/writing-on-github/getting-started-with-writing-and-formatting-on-github/about-writing-and-formatting-on-github) for more info.

### Building locally

The documentation dependencies are defined in the `docs` dependency group in `pyproject.toml`. Install them and serve the site with live reload:

```bash
pip install --group docs
mkdocs serve -f docs/mkdocs.yml
```

The site is then available at `http://localhost:8000`. Run `mkdocs build --strict` to catch broken links and invalid navigation before pushing.

### Publishing

Documentation is published to GitHub pages [via GitHub Actions](https://squidfunk.github.io/mkdocs-material/publishing-your-site/#with-github-actions) on every push to `master` branch.

See `.github/workflows/gh-pages.yml` file for more info.
