# The Python module bitsim: pybind11 bindings of the core of bitsim, built with
# pip install . at the top of the repository (see pyproject.toml), or with
# cmake -DBITSIM_PYTHON=ON for development
FIND_PACKAGE(Python 3.9 REQUIRED COMPONENTS Interpreter Development.Module)
FIND_PACKAGE(pybind11 2.11 CONFIG REQUIRED)

FILE(GLOB BITSIM_PYTHON_SRCS CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp)
PYBIND11_ADD_MODULE(_bitsim ${BITSIM_PYTHON_SRCS})
TARGET_LINK_LIBRARIES(_bitsim PRIVATE bitsimlib)
TARGET_COMPILE_DEFINITIONS(_bitsim PRIVATE BITSIM_PYTHON_VERSION="${BITSIM_VERSION}")
BITSIM_SET_WARNINGS(_bitsim)

IF(SKBUILD)
	INSTALL(TARGETS _bitsim LIBRARY DESTINATION bitsim)
ELSE()
	# For development, without pip: put the module next to the Python files of
	# the package, then PYTHONPATH=python
	ADD_CUSTOM_COMMAND(TARGET _bitsim POST_BUILD
		COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:_bitsim> ${CMAKE_CURRENT_SOURCE_DIR}/bitsim/)
ENDIF()
