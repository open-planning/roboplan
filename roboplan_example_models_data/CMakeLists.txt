cmake_minimum_required(VERSION 3.22)
project(
  roboplan_example_models_data
  VERSION 0.9.0
  LANGUAGES NONE)

# PyPI-only: ships the models once as a pure wheel, into the same prefix that
# the roboplan-example-models wheels look them up in. All other builds install
# the models from roboplan_example_models directly.
install(DIRECTORY ../roboplan_example_models/models
        DESTINATION share/roboplan_example_models)
