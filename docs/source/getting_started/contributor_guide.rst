Contributor Guide
=================

Thank you for considering a contribution to RoboPlan!

Please make sure to follow the :doc:`design philosophy </design/philosophy>` and :doc:`Installation </getting_started/installation>` pages.

If you're not sure what to work on, take a look at any of the `open issues <https://github.com/open-planning/roboplan/issues>`_ or the :doc:`Project Ideas </getting_started/project_ideas>` pages.


Creating Python Bindings
------------------------

We use `nanobind <https://github.com/wjakob/nanobind>`_ to generate Python bindings.
As described in the :doc:`Design Philosophy </design/philosophy>` page, you should bias towards implementing functionality in C++ and creating Python bindings.
There are exceptions; for example, if you're making Python-specific utilities for examples, visualization, etc.

The Python bindings source code can be found in the ``bindings`` subfolder for each package.
When you build the project, the bindings should also be built automatically.

Bound methods and functions keep their C++ names (camelCase), and bound data members keep their snake_case names.
Return results by value, and convert ``tl::expected`` results with ``unwrap_expected()`` (from ``roboplan_bindings/expected.hpp``) so that errors raise a ``RuntimeError`` in Python.
Release the GIL (``nanobind::call_guard<nanobind::gil_scoped_release>()``) around long-running calls such as planning.

Python tests live in ``<package>/bindings/test/test_*.py`` and load robot models through ``roboplan.example_models``.
Register them with ``ament_add_pytest_test`` in ``bindings/test/CMakeLists.txt`` so colcon runs them too; ``roboplan_rrt/bindings/test`` is a good template.

``nanobind`` has the ability to `generate stub files <https://nanobind.readthedocs.io/en/latest/typing.html#stub-generation>`_ for type checking and IDE integration.
Depending on how you build the project, these stub files may be symbolic links or use a different version of ``nanobind`` than what we standardize on.
The best way of making sure the stubs are up to date is by using Pixi:

::

    pixi run -e ci install

This uses the ``ci`` environment in our Pixi project to ensure that the build is done via copy, not symbolic link mechanism.

... but don't worry!
A helpful CI check will tell you if the stub files don't agree.


Coding Conventions
------------------

A few conventions that are easy to miss when reading the code.

The size of a configuration (``nq``) and the size of velocities, accelerations, and Jacobian columns (``nv``) are not always the same, for example when a model has continuous joints.
Don't assume they match.
Everything uses SI units and radians.

Any new approach should support all major joint types, including continuous, planar, and floating joints.
Pinocchio has the tools to help with this, such as ``pinocchio::integrate`` and ``pinocchio::difference``.

Recoverable errors are returned as ``tl::expected<T, std::string>``, and exceptions are reserved for violated constructor or setup invariants.
If something goes wrong, please don't return placeholder data or silently skip a step.

Before adding a new third-party dependency (via ``FetchContent``, ``find_package``, or vendored), please check with the maintainers first.
As a rule of thumb, it should be easily available on conda-forge or the ROS buildfarm, so that users can avoid building from source.
Changes to ``package.xml`` and ``pyproject.toml`` files require maintainer review (see ``.github/CODEOWNERS``).
Configuring the Pixi superbuild fails if a library links a package it must not (e.g., ``roboplan_core`` linking an algorithm package, or a private dependency becoming public); see ``superbuild/module_split.cmake``.
``pixi run lint`` runs ``scripts/check_package_rules.py`` for the binding and test rules above, and ``pixi run clang-tidy-custom`` runs package-specific query checks such as OInK's.

When calling Pinocchio, ProxSuite, Eigen, or toppra, check the signature in the installed headers (e.g., ``.pixi/envs/default/include``) rather than relying on memory.

Finally, don't loosen a tolerance or assertion just to get a test to pass, and make sure to test error paths and boundary cases too.
New options should be validated like the existing ones, with a test for each bound.


Package Notes
-------------

Invariants that are easy to break when changing a specific package.

- ``roboplan_rrt``: RRT-Connect, RRT*, and ``fast_return`` are combinable ``RRTOptions`` on the single ``RRT`` class.
  nanoflann is a private dependency and must not appear in the public headers.
- ``roboplan_toppra``: spline fitting modes are ``SplineFittingMode`` values on the single ``PathParameterizerTOPPRA`` class.
  Upstream toppra types appear in ``toppra.hpp``, so changing them changes the public API.
- ``roboplan_oink``: ProxSuite is a private dependency and must not appear in the public headers.
  ``Oink`` and each barrier use their own ``pinocchio::Data`` (through a ``SceneContext``), never the ``Scene``'s.
  Only warm start ProxQP from a successful solve.
  A new task, constraint, or barrier needs a registered C++ test, a binding, and Python test coverage.
- ``roboplan_cartesian_planning``: depends on ``roboplan_oink`` and ``roboplan_toppra``, not ``roboplan_simple_ik``.
  The OInK solver and TOPP-RA parameterizer are built once in the constructor and reused across ``plan()`` calls.
  Extend the existing retry loops in ``cartesian_path_planner.cpp`` rather than adding new retry layers.


Running Tests and Generating Documentation
------------------------------------------

When working on your contributions, make sure the unit tests pass and the documentation looks good.
Of course, you should add your own tests and documentation depending on what you are working on!
When adding unit tests, ensure you test both the C++ and Python sides (Coding Assistants are great at porting tests over to other languages).

Testing instructions for each installation workflow are on the :doc:`Installation </getting_started/installation>` page.
The same page covers running the linters and ``clang-tidy``, which CI also checks.

If you are making changes that you think could affect the examples, we also recommend manually running the relevant examples to check that they still work.
(Or even better, if you have ideas for automatically testing all the examples, that would be a great contribution!)

To generate the documentation on your end, ``cd`` to the ``docs`` subfolder of the repository.

First, install the requirements (we recommend using a virtual environment).
The C++ API docs are extracted with `Doxygen <https://www.doxygen.nl/>`_, which is not a Python package, so install it separately (e.g., ``apt install doxygen``, ``brew install doxygen``, or ``conda install doxygen``).

::

    pip3 install -r python_docs_requirements.txt

Then, build the documentation.
The C++ and Python API docs are generated automatically.

::

    rm -rf build/
    make html

You can view the generated documentation in your browser.

::

    open build/html/index.html

When you submit a pull request, you can also access the built documentation from your branch from the `ReadTheDocs <https://about.readthedocs.com/>`_ CI job.


Pull Requests
-------------

Pull requests are squash-merged and the title becomes the changelog entry, so please keep it short and imperative (e.g., "Add ...").
There is no need to edit ``CHANGELOG.rst``, since it is generated at release time.


On Coding Assistant Usage
-------------------------

Coding assistants such as Claude Code, GitHub Copilot, etc. are powerful tools that contributors are welcome to use!
However, be advised that *you are ultimately responsible for your code*.
Please make sure you aren't just "vibe coding" changes without reviewing your work first.

Additionally, you should keep in mind the human maintainers and/or reviewers looking at your code.
When interacting with maintainers through Git issues or pull requests, please refrain from copying feedback and pasting back blatantly AI-generated responses.

As a general rule, if it will take reviewers more effort to review your code and/or responses than it took you to generate them, please reconsider your level of effort.
The maintainers will close contributions that are obviously AI generated without verification or consideration for maintainers.
