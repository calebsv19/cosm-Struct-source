# Build Struct 0.2.1

Use an Apple Silicon Mac with the Xcode command-line tools, Make, curl, and
Python 3.12 or newer. The viewer also needs pkg-config, SDL2, SDL2_ttf, a
Vulkan loader, and MoltenVK. The optional Khronos validation layer supports
the viewer's Vulkan validation mode.

From the extracted `structural_sim` directory, download the pinned public
fabriC source archives and prepare the verified build inputs.

```sh
out="$(mktemp -d /private/tmp/struct-build.XXXXXXXX)"
curl -fL https://codeload.github.com/calebsv19/cosm-fabriC/tar.gz/45e207fa848412edb67c63b48998ec65e9450c1b -o "$out/headless.tar.gz"
curl -fL https://codeload.github.com/calebsv19/cosm-fabriC/tar.gz/23c94f30ecd22733a96c8ab7476755c407cd31f7 -o "$out/viewer.tar.gz"
python3 -B tools/prepare_dependencies.py --headless "$out/headless.tar.gz" \
  --viewer "$out/viewer.tar.gz" --output "$out/deps"
make DEPS_DIR="$out/deps" BUILD_DIR="$out/build" run-headless-smoke test
make DEPS_DIR="$out/deps" BUILD_DIR="$out/build" gui-run
```

The dependency tool verifies every selected public file against
[SOURCE.json](../SOURCE.json), checks the separately licensed
[shared overlay](../third_party/shared-overlay/MANIFEST.json), and combines the
two into the exact shared inputs required by Struct. The viewer build copies
its renderer inputs into its build directory. The `test` target runs the Struct
application regression suite. Shared-core development tests live in their
respective upstream source trees. Run it from the source tree
while the prepared dependencies and build output are available.

For an explicit Vulkan driver, set `VK_DRIVER_FILES` to the installed MoltenVK
ICD JSON. For validation, set `SS_UI_VALIDATION=1` and point `VK_LAYER_PATH` to
the Khronos validation manifest directory. The manifest must resolve the
installed validation library.

## Headless and Conduct integration

The native CLI is `"$out/build/bin/structural_sim"`. For example, run
`"$out/build/bin/structural_sim" solve-static examples/cantilever_nodal.json`.
The same binary provides `agent-stdio` and `mcp-stdio`. Use `--input-root` to
set the workspace boundary for those transports.

For [Conduct 0.1.2](https://github.com/calebsv19/cosm-Conduct-source/releases/tag/v0.1.2),
set `CONDUCT_STRUCT_TOOLS` to the absolute path of this Struct checkout's
`tools` directory. It contains the `ss4` and `ss9` packages and their
companion modules. Set `THERMAL_STUDY_STRUCTURAL` to the built executable for
Conduct's desktop workflows. For Conduct's `test-heated-member` Make target,
pass that executable as `STRUCTURAL_NATIVE` and select a fresh
`HEATED_REPORT` path.
