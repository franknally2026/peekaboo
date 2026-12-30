# The core's changes that its pinned commit doesn't have yet: cmake/winuae-patches/*.patch, in
# order, onto the tree FetchContent fetched (CMakeLists.txt's PATCH_COMMAND, run in that tree).
# Never run on a development clone, external/winuae: that is built as it stands.
# Starting from the pin each time, so a run again after a change of the patches is safe.
file(GLOB _patches LIST_DIRECTORIES false "${PATCH_DIR}/*.patch")
list(SORT _patches)
foreach(_args "reset;--quiet;--hard;${PIN}" "clean;-fdq")
    execute_process(COMMAND "${GIT}" ${_args} COMMAND_ERROR_IS_FATAL ANY)
endforeach()
foreach(_patch IN LISTS _patches)
    get_filename_component(_name "${_patch}" NAME)
    message(STATUS "The core: ${_name}")
    execute_process(COMMAND "${GIT}" apply --whitespace=nowarn "${_patch}"
                    COMMAND_ERROR_IS_FATAL ANY)
endforeach()
