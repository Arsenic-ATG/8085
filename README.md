<!-- TODO: add a banner here -->
# 8085

The [Intel 8085](https://en.wikipedia.org/wiki/Intel_8085) is a classic 8-bit microprocessor that was widely used in the 1970s and 1980s in a variety of computer systems. This project is a software emulator for the 8085 processor using C++ programming language. The emulator allows users to run programs written for the 8085 on modern computer systems.

## Prerequisites

### For user ( If you just want to just use this project ) 👩‍🔧

  - Standard C++ compiler ( supporting C++17 or above )
  - For a CMake build, see the developer prerequisites below.

### for developers ( If you want to contribute to this project ) 🧑‍💻

  - A text editor to view/edit code
  - Git version control system
  - A C++20 compiler for the CMake build
  - CMake and the build tool for your chosen [generator](https://cmake.org/cmake/help/latest/manual/cmake-generators.7.html), such as Ninja, Make or Visual Studio
  - Network access for the initial configuration, which uses Git to fetch GoogleTest

## Installation instructions 👩‍🏫

### Using CMake

These examples use CMake 3.25.1 on Linux. From the repository root, configure a build directory and build with the default generator.

```shell
cmake -S . -B build
cmake --build build
```

Run `cmake --help` to list the generators available on your system. GNU Make is only needed if you choose a generator that uses it. For example, with Ninja installed, you can use:

```shell
cmake -S . -B build-ninja -G Ninja
cmake --build build-ninja
```

Use a separate build directory for each generator. For a multi-configuration generator such as Visual Studio, choose a configuration at build time with `cmake --build build --config Release`.

The default build produces a static library and a test executable. With Unix Makefiles on Linux, these are `build/src/lib8085.a` and `build/tests/emulatorTest`. Multi-configuration generators can add a configuration subdirectory such as `Release`.

If a build fails, please open an issue with your platform, generator, CMake version and the error output. Reports from Windows users are especially welcome.

### without using Cmake

All the source code is present in the [`/src`](./src) subdirectoy of the project. The project currently only contains a header file and a source file pair with no additional dependency ( at least none for building ) so compilation command should not be complicated at all.

you can simply use your standard C++ compiler to compile the code and use `ar` ( [archiver](https://en.wikipedia.org/wiki/Ar_(Unix)) ) that usually comes bundled with UNIX to create static/dynamic library ( according to your choice ) from the project.

Here is the sequence of instructions that you would be performing ( you can use whatever compiler you have on your machine, I am using gcc here in this example )

``` shell
$ cd src
$ g++ -c cpu.cpp -std=c++2a -o cpu.o
$ ar rcs lib8085.a cpu.o
```

## Contribution 🤩

If you want to contribute to the project, then make sure you can build the project properly before proceeding ( not always applicable for small documentation changes ), feel free to use [discussion section](https://github.com/Arsenic-ATG/8085/discussions) or the [issue section](https://github.com/Arsenic-ATG/8085/issues) in case you have any difficulties during the process.

There are multiple ways in which you can contribute to the project 

1. Code contribution
2. Testing
3. Documentation
4. Feedback

have a look at CONTRIBUTING.md ( currently work in progress ) for more detailed explanation about contributing to the project.

## The API 🤖

WIP

## Feedback ✍️

You can star the project, use discussion section, issue section or even mail me your feedback about what all you like and what all can be improved in future versions of the software

## Support the project 💪

I currently don't take any monetary support so the only way to support this project currently is to give a feedback which can also be as simple as giving this repository a star on GitHub.

## License

[![License](http://img.shields.io/:license-mit-blue.svg?style=flat-square)](./LICENSE)

- **[MIT license](./LICENSE)**
- Copyright 2023 © <a href="https://github.com/Arsenic-ATG" target="_blank">Ankur Saini</a>.
