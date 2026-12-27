#!/usr/bin/env python3
"""Check that every example is built and documented.

The examples live in examples/<section>/<name>/, with the source <name>.cpp. Every one
- is built by its section: examples/<section>/CMakeLists.txt has BITSIM_ADD_EXAMPLE(<name> ...);
- has a page <name>.md whose first line is
      \\page bitsim_example_<name> <title>
- shows its code: the page has an \\include of every source of the example, its headers, scripts
  and JSON files too. Scripts that only make a GIF for the page, *gif*.py, are left out;
- is linked from examples/examples.md.

Usage: ci/check_example_docs.py [path-to-bitsim]
"""
import re
import sys
from pathlib import Path


# The files of an example that its page must show
CODE = {".cpp", ".cu", ".h", ".ino", ".py", ".json"}


def missing_code(directory: Path, page: str) -> list[str]:
    """The files of the example in directory that its page does not include."""
    included = {Path(name).name for name in re.findall(r"\\include(?:\{[^}]*\})? +(\S+)", page)}
    return [str(path.relative_to(directory)) for path in sorted(directory.rglob("*"))
            if path.suffix in CODE and "gif" not in path.name and path.name not in included]


def main() -> int:
    root = Path(sys.argv[1] if len(sys.argv) > 1 else Path(__file__).resolve().parents[1])
    examples = root / "examples"
    index = (examples / "examples.md").read_text()
    linked = set(re.findall(r"\\ref bitsim_example_([a-z0-9_]+)\b", index))

    errors = []
    names = []
    for source in sorted(examples.glob("*/*/*.cpp")):
        directory = source.parent
        if source.stem != directory.name:
            continue
        name = directory.name
        section = directory.parent
        names.append(name)

        cmake = section / "CMakeLists.txt"
        built = cmake.exists() and re.search(rf"BITSIM_ADD_EXAMPLE\({name}\b", cmake.read_text())
        if not built:
            errors.append(f"{cmake.relative_to(root)} does not build {name}: add BITSIM_ADD_EXAMPLE({name})")

        page = directory / f"{name}.md"
        if not page.exists():
            errors.append(f"{name} has no page: add {page.relative_to(root)}")
            continue
        text = page.read_text()
        first = text.splitlines()[0] if text else ""
        if not re.fullmatch(rf"\\page bitsim_example_{name} \S.*", first):
            errors.append(f"{page.relative_to(root)}: the first line must be "
                          f"'\\page bitsim_example_{name} <title>', not '{first}'")
        for path in missing_code(directory, text):
            errors.append(f"{page.relative_to(root)} does not show {path}: add an \\include of it")
        if name not in linked:
            errors.append(f"examples/examples.md does not link to \\ref bitsim_example_{name}")

    duplicates = sorted({n for n in names if names.count(n) > 1})
    for name in duplicates:
        errors.append(f"two examples are called {name}: the executables and pages would clash")

    # Anchors inside a page, such as bitsim_example_<name>_mqtt, are fine to link to
    for name in sorted(linked - set(names)):
        if not any(name.startswith(n + "_") for n in names):
            errors.append(f"examples/examples.md links to bitsim_example_{name}, which does not exist")

    for error in errors:
        print(f"error: {error}")
    if not errors:
        print(f"{len(names)} examples are built, have a page that shows their code, and are linked from examples.md")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
