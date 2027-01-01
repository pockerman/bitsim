\page bitsim_install Installing bitsim

bitsim is a C++20 library that is built from source with CMake. This page lists what it needs, and shows how to
build it, install it and use it in a project of your own. It then shows how to run one of the examples, and how to
build this documentation.

The commands are for Ubuntu 24.04, from the root of the repository:

@code{.sh}
git clone https://github.com/pockerman/bitsim.git
cd bitsim
@endcode

## Dependencies

| Dependency | Needed for | Installed by |
| ---------- | ---------- | ------------ |
| CMake 3.20 or newer, a C++20 compiler | everything | `ci/install_deps.sh` |
| Boost 1.74 or newer, Eigen3 | everything | `ci/install_deps.sh` |
| <a href="https://github.com/gabime/spdlog">spdlog</a> 1.9 or newer | logging | `ci/install_deps.sh` |
| OpenCV | `ENABLE_OPENCV` | `ci/install_deps.sh` |
| Paho MQTT C and C++ | `ENABLE_MQTT` | `ci/install_deps.sh`, built from source |
| GoogleTest | `ENABLE_TESTS` | `ci/install_deps.sh` |
| Project Chrono with its Irrlicht module | `ENABLE_CHRONO`, `BITSIM_IRRLICHT` | `ci/build_chrono.sh` |

bitsim also uses <a href="https://github.com/nlohmann/json">nlohmann/json</a> and
<a href="https://github.com/elnormous/HTTPRequest">HTTPRequest</a>, which are included
in `src/bitsim/extern`.

Install everything except Chrono with

@code{.sh}
./ci/install_deps.sh
@endcode

## Project Chrono

bitsim needs a specific commit of Chrono's main branch; the 9.0.1 release lacks the
CMake targets and API that bitsim uses. To build that commit, first install the packages
Chrono needs and then build it under a prefix of your choice:

@code{.sh}
./ci/install_deps.sh --with-chrono-deps
./ci/build_chrono.sh $HOME/opt/chrono
@endcode

`--with-chrono-deps` also patches `/usr/include/irrlicht/irrXML.h`, which does not
compile as C++20.

Skip this section and configure with `-DENABLE_CHRONO=OFF` if you do not need the
simulations.

## Build

@code{.sh}
cmake -B build -DCMAKE_BUILD_TYPE=Release -DENABLE_TESTS=ON -DCMAKE_PREFIX_PATH=$HOME/opt/chrono
cmake --build build --parallel 4
ctest --test-dir build --output-on-failure
@endcode

`--parallel` with no number runs as many compilers as it likes. Each file that includes Chrono or
Irrlicht takes 1 to 1.5 GB to compile, so on a machine with 16 GB give it a number, `4` or fewer.

If CMake finds a `fmt` other than the one spdlog was built with, the build fails in spdlog's headers.
Anaconda on the `PATH` is a common cause: pass `-Dfmt_DIR=/usr/lib/x86_64-linux-gnu/cmake/fmt`.

| Option | Default | Description |
| ------ | ------- | ----------- |
| `ENABLE_CHRONO` | `ON` | Project Chrono simulation. Add `-DCMAKE_PREFIX_PATH=<prefix>` for a non-system install |
| `ENABLE_MQTT` | `ON` | Paho MQTT support |
| `ENABLE_OPENCV` | `ON` | OpenCV support |
| `ENABLE_FEM` | `ON` | The finite elements, \ref bitsim_fem, and the examples and Python module `bitsim.fem` that use them. They need nothing beyond bitsim's own dependencies; turn them off if you do not use them |
| `ENABLE_EXAMPLES` | `ON` | Build the examples, see \ref bitsim_examples |
| `ENABLE_TESTS` | `OFF` | Build the tests |
| `BITSIM_IRRLICHT` | `ON` | Irrlicht visualization. Requires `ENABLE_CHRONO` |
| `BITSIM_LOG` | `ON` | Compile in the library's log messages. The environment variable `SPDLOG_LEVEL` sets their level at run time, for example `SPDLOG_LEVEL=warn` |
| `BITSIM_WERROR` | `OFF` | Treat warnings as errors in Debug builds |
| `BITSIM_SANITIZE` | `OFF` | Build with AddressSanitizer and UndefinedBehaviorSanitizer. Run the tests with `LSAN_OPTIONS=suppressions=ci/lsan.supp` |

## Install

@code{.sh}
cmake -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$HOME/opt/bitsim
cmake --build build --parallel 4
cmake --install build
@endcode

Without `-DCMAKE_INSTALL_PREFIX` bitsim installs into its source tree, `install/opt` for a
Release build and `install/dbg` for a Debug build. Under the prefix you get

| Path | What |
| ---- | ---- |
| `lib/libbitsimlib.so` | the library |
| `include/bitsim/` | the headers, with the generated `bitsim_config.h` and `bitsim_version.h` |
| `share/bitsim/` | the robot definitions, `robots/` |
| `lib/cmake/bitsim/` | the CMake package |

## Use bitsim from another project

@code{.cmake}
find_package(bitsim 22 REQUIRED)
target_link_libraries(my_target PRIVATE bitsim::bitsim)
@endcode

Configure the project with `-DCMAKE_PREFIX_PATH=$HOME/opt/bitsim`, and add the Chrono prefix to
it if bitsim was built with Chrono, for example `-DCMAKE_PREFIX_PATH="$HOME/opt/bitsim;$HOME/opt/chrono"`.
`bitsim::bitsim` brings the include directories, the compile definitions and the libraries
bitsim needs. The package also sets `bitsim_WITH_CHRONO`, `bitsim_WITH_FEM`, `bitsim_WITH_IRRLICHT`,
`bitsim_WITH_MQTT` and `bitsim_WITH_OPENCV` to say what bitsim was built
with, and `bitsim_DATA_DIR` to the installed definitions.

`bitsim::consts::ROBOTS_DIR` points into the directory
returned by `bitsim::consts::data_dir()`. It is

1. the directory in the environment variable `BITSIM_DATA_DIR`, if it is set;
2. otherwise the source tree bitsim was built from, if it still exists, so that a build
   uses the definitions you edit;
3. otherwise `share/bitsim` under the install prefix.

## Run an example {#bitsim_install_run_example}

You do not need to build everything to try one example. Each example is a CMake target with the example's
name. For example, for `grid_planning`, which is in the section `05_motion_planning`:

@code{.sh}
# 1. Configure, once
cmake -B build -DCMAKE_BUILD_TYPE=Release -DENABLE_CHRONO=OFF -DENABLE_OPENCV=OFF -DENABLE_MQTT=OFF

# 2. Build the library and this example only
cmake --build build --parallel 2 --target grid_planning

# 3. Run it, from its own directory
cd build/examples/05_motion_planning/grid_planning
./grid_planning
@endcode

The first build takes the longest, as it compiles the library. After you change the example, repeat steps 2
and 3, step 2 from the root of the repository.

- **Where it is.** The program of an example is `build/examples/<section>/<example>/<example>`, as its source is
  in `examples/<section>/<example>/`. \ref bitsim_examples lists them all.
- **Run it from its own directory.** Some examples read a file that the build puts next to the program, such as
  a JSON configuration, and some write files where they run.
- **What it needs.** The commands above leave out Chrono, OpenCV and MQTT, which many examples do not need. The
  page of an example says what it needs. For one with Chrono, configure without `-DENABLE_CHRONO=OFF`, and
  with `-DCMAKE_PREFIX_PATH=$HOME/opt/chrono`.
- **Its options.** Some examples take arguments, which their pages list. Most that can show a window open it
  with `--render`.

If the build says `No rule to make target`, the name is misspelt, or the example needs something that the build
was configured without. In the second case the configuration, step 1, printed a line such as

@code{.unparsed}
-- Example diff_drive_mpc needs CHRONO; not building it
@endcode

To run all the examples that need no hardware, server or window, build everything with `-DENABLE_TESTS=ON` and
use `ctest --test-dir build -L examples`.

## Build the documentation {#bitsim_install_documentation}

The documentation site is built from its own repository,
<a href="https://github.com/pockerman/bitsim_bitrl_docs">bitsim_bitrl_docs</a>, which has bitsim and bitrl
as git submodules in `libs/`. It needs <a href="https://www.doxygen.nl/">Doxygen</a> 1.15, the version the
site is published with, and <a href="https://www.graphviz.org/">Graphviz</a> for the diagrams.

@code{.sh}
git clone --recurse-submodules https://github.com/pockerman/bitsim_bitrl_docs
cd bitsim_bitrl_docs
doxygen Doxyfile
@endcode

The site is written to `docs/html`; open `docs/html/index.html` in a browser. In a clone made without
`--recurse-submodules`, get the submodules with `git submodule update --init`.

With an older Doxygen, such as the one of Ubuntu, the pages come out empty, because `doc/header.html` is
written for 1.15. Build without that header; the site then has no C++/Python tabs on the example pages:

@code{.sh}
(cat Doxyfile; echo "HTML_HEADER =") | doxygen -
@endcode

Every night the repository moves the two submodules to the latest commit of each library and rebuilds the
site. To do the same on your machine, before running Doxygen:

@code{.sh}
git submodule update --remote libs/bitsim libs/bitrl
@endcode

| File | What |
| ---- | ---- |
| `Doxyfile` | the Doxygen settings: the inputs, `libs/bitsim`, `libs/bitrl` and `doc/`, and the output |
| `DoxygenLayout.xml` | the menu at the top of every page |
| `doc/index.md` | the front page |
| `doc/*.md` | the guides to bitsim |
| `doc/bitrl/*.md` | the pages about bitrl |
| `libs/bitsim/doc` | the pages that live with bitsim, such as this one |
| `libs/bitsim/examples`, `libs/bitrl/examples` | the examples and their pages, in the libraries themselves |

A new guide is a Markdown file in `doc/` whose first line is a Doxygen page command with the page's id and
title, as in the guides already there. To put it in the menu, add it to `DoxygenLayout.xml`.
