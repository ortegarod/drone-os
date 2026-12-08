# Computes DRONE_CORE_GIT_SHA at build time and writes OUT_FILE only when changed.
# Appends "-dirty" when tracked files have uncommitted changes.

if(DEFINED OVERRIDE_SHA AND NOT "${OVERRIDE_SHA}" STREQUAL "")
  set(COMPUTED_SHA "${OVERRIDE_SHA}")
else()
  get_filename_component(_REPO_ROOT "${SRC_DIR}/../.." ABSOLUTE)
  execute_process(
    COMMAND git -c safe.directory=* --no-optional-locks "--git-dir=${_REPO_ROOT}/.git" rev-parse --short=12 HEAD
    OUTPUT_VARIABLE _GIT_SHA
    OUTPUT_STRIP_TRAILING_WHITESPACE
    RESULT_VARIABLE _GIT_RC
    ERROR_QUIET
  )
  if(_GIT_RC EQUAL 0 AND NOT "${_GIT_SHA}" STREQUAL "")
    # Full checkout has fleet_api/ alongside src/; dev container mounts .git:ro and src/ only.
    if(EXISTS "${_REPO_ROOT}/fleet_api")
      execute_process(
        COMMAND git -c safe.directory=* --no-optional-locks "--git-dir=${_REPO_ROOT}/.git" "--work-tree=${_REPO_ROOT}" status --porcelain --untracked-files=no
        WORKING_DIRECTORY "${_REPO_ROOT}"
        OUTPUT_VARIABLE _GIT_DIRTY
        OUTPUT_STRIP_TRAILING_WHITESPACE
        RESULT_VARIABLE _STATUS_RC
        ERROR_QUIET
      )
    else()
      execute_process(
        COMMAND git -c safe.directory=* --no-optional-locks "--git-dir=${_REPO_ROOT}/.git" "--work-tree=${_REPO_ROOT}" status --porcelain --untracked-files=no -- src
        WORKING_DIRECTORY "${_REPO_ROOT}"
        OUTPUT_VARIABLE _GIT_DIRTY
        OUTPUT_STRIP_TRAILING_WHITESPACE
        RESULT_VARIABLE _STATUS_RC
        ERROR_QUIET
      )
    endif()
    if(_STATUS_RC EQUAL 0 AND NOT "${_GIT_DIRTY}" STREQUAL "")
      set(COMPUTED_SHA "${_GIT_SHA}-dirty")
    else()
      set(COMPUTED_SHA "${_GIT_SHA}")
    endif()
  else()
    set(COMPUTED_SHA "unknown")
  endif()
endif()

set(_NEW_CONTENT "#pragma once\n#define DRONE_CORE_GIT_SHA \"${COMPUTED_SHA}\"\n")
get_filename_component(_OUT_DIR "${OUT_FILE}" DIRECTORY)
file(MAKE_DIRECTORY "${_OUT_DIR}")

set(_OLD_CONTENT "")
if(EXISTS "${OUT_FILE}")
  file(READ "${OUT_FILE}" _OLD_CONTENT)
endif()

if(NOT "${_OLD_CONTENT}" STREQUAL "${_NEW_CONTENT}")
  file(WRITE "${OUT_FILE}" "${_NEW_CONTENT}")
endif()
