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

- **Dimensions:** use ``nq`` for the size of configurations and ``nv`` for velocities, accelerations, and Jacobian columns.
  Do not assume they are equal (e.g., for continuous joints or floating bases).
  Use SI units and radians everywhere.
- **Error handling:** recoverable failures return ``tl::expected<T, std::string>``.
  Reserve exceptions for violated constructor or setup invariants.
  Fail loudly: never return placeholder data or silently skip a step.
- **Dependencies:** a new third-party dependency (``FetchContent``, ``find_package``, or vendored) should be discussed with the maintainers first.
  As a rule of thumb, it should be easily available on conda-forge or the ROS buildfarm, so that users can avoid source builds.
- **Tests:** do not weaken a tolerance or assertion to make a test pass, and cover error paths and boundary cases.


Running Tests and Generating Documentation
------------------------------------------

When working on your contributions, make sure the unit tests pass and the documentation looks good.
Of course, you should add your own tests and documentation depending on what you are working on!
When adding unit tests, ensure you test both the C++ and Python sides (Coding Assistants are great at porting tests over to other languages).

Testing instructions for each installation workflow are on the :doc:`Installation </getting_started/installation>` page.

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

Pull requests are squash-merged and the title becomes the changelog entry, so keep it short and imperative (e.g., "Add ...").
Do not edit ``CHANGELOG.rst``; it is generated at release time.


On Coding Assistant Usage
-------------------------

Coding assistants such as Claude Code, GitHub Copilot, etc. are powerful tools that contributors are welcome to use!
However, be advised that *you are ultimately responsible for your code*.
Please make sure you aren't just "vibe coding" changes without reviewing your work first.

Additionally, you should keep in mind the human maintainers and/or reviewers looking at your code.
When interacting with maintainers through Git issues or pull requests, please refrain from copying feedback and pasting back blatantly AI-generated responses.

As a general rule, if it will take reviewers more effort to review your code and/or responses than it took you to generate them, please reconsider your level of effort.
The maintainers will close contributions that are obviously AI generated without verification or consideration for maintainers.

The repository also contains ``AGENTS.md`` files with instructions for coding assistants.
They link back to this guide instead of repeating it.
