find_package(ament_cmake_pytest REQUIRED)
ament_add_pytest_test(test_import_bindings test_import_bindings.py TIMEOUT 300)
ament_add_pytest_test(test_example_urdf_without_srdf
                      test_example_urdf_without_srdf.py TIMEOUT 300)
