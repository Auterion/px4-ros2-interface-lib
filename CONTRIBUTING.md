# Contributing

Fork the repository and open a pull request against `main`.
Say in the description how you tested the change.
The commit titles end up in the changelog.

## Development
For development, install the pre-commit scripts:
```shell
pre-commit install
```

### CI
CI runs a number of checks which can be executed locally with the following commands.
Make sure you have the ROS workspace sourced.

#### clang-tidy
```shell
./scripts/run-clang-tidy-on-project.sh
```

#### Unit tests
You can either run the unit tests through colcon:
```shell
colcon test --packages-select px4_ros2_cpp --ctest-args -R unit_tests
colcon test-result --verbose
```
Or directly from the build directory, which allows to filter by individual tests:
```shell
./build/px4_ros2_cpp/px4_ros2_cpp_unit_tests --gtest_filter='xy*'
```

#### Linters (code formatting etc)
These run automatically when committing code. To manually run them, use:
```shell
pre-commit run -a
```

#### Dependencies
In a ROS container, `scripts/build-debian-packages.sh --check-dependencies` builds the packages like the ROS build farm, with only the dependencies that `package.xml` names.

### Integration tests
The integration tests need a running PX4.
They run in the CI of PX4, see [Integration Testing](https://docs.px4.io/main/en/test_and_ci/integration_testing_px4_ros2_interface).
You don't have to run them before you open a pull request.

## Releases
The [release workflow](.github/workflows/release.yml) looks for a new PX4 version once a day.
It builds and tests the `release/X.Y` branch of that PX4 version, tags it with `vX.Y.0` and publishes the Debian packages.
If something does not build, there is no tag, and it tries again the next day.
The very first release is started by hand with the name of the branch. If it fails, start it again, because the workflow does nothing by itself until there is a release.
Only Rolling may fail, then its packages are missing in the release.
If only the last job, `publish`, fails, the tag is there already. Use "Re-run failed jobs" in that case, because the next night finds nothing to do.

To release a fix, merge it into the release branch and run the workflow by hand with the name of the branch. The oldest one that works is `release/1.18`.
The workflow sets the version and writes the changelogs.
Do the same if a patch release of PX4 changes a message. The workflow does not look for that.

To take a release back, delete it on the release page and keep the tag.
Without the tag, the workflow makes it again the next day.
