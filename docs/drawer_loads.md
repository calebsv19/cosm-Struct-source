# Compare drawer loads

The Python command `tools/drawer_support.py compare-loads` checks how two observed payloads contribute to the reactions at four supports in closed, intermediate and extended drawer configurations. This command ships in reviewed source revision `source-0.2.1-r2`. It runs against a native Struct executable built from source.

Follow [Build Struct from source](building.md) to prepare the dependencies. From the extracted source directory, build the executable and run the example below in the same shell. The example authors a synthetic drawer study with two payloads named `contents` and `tools`, records both observations, and saves the results in a fresh directory.

```sh
make DEPS_DIR="$out/deps" BUILD_DIR="$out/build" build
native="$out/build/bin/structural_sim"
python3 -B tests/test_drawer_pair.py --binary "$native" --evidence "$out/drawer-example"
python3 -B tools/drawer_support.py compare-loads "$out/drawer-example/bundle" \
  --payloads contents tools --binary "$native"
```

For each configuration, the command repeats the native solves and removes the two selected loads together. It compares that joint change with the sum of the individual changes at each support and about the drawer datum. Each vector contains three world-axis forces in newtons followed by three moments in newton-metres. Each support uses its own location as its moment reference.

Exit code 0 means the reactions agree within the comparison tolerances. Code 1 means they differ. Code 2 reports unavailable observations or a refused input. An observation applies only to the configuration where it was recorded. Keep the executable that authored the bundle for replay. You can run the independent elastic support check with `python3 -B tests/test_drawer_elastic_partition.py --binary "$native"`.

These comparisons apply to the authored linear-static model, including its geometry, support stiffnesses and loads. Dynamic response, hardware capacity and vehicle installation safety require separate evidence.
