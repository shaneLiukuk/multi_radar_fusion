#   The architecture to compile for. Default: x86_64.
# QNX_HOST:
#   Environment variable to QNX host build tools location.
# QNX_TARGET:
#   Environment variable to QNX target location.

set(CMAKE_SYSTEM_NAME QNX)
set(CMAKE_SYSTEM_PROCESSOR aarch64)
set(CPUVARDIR aarch64le)

#Check environment variables
if ("$ENV{QNX_HOST}" STREQUAL "")
    message(FATAL_ERROR "QNX_HOST environment variable not set")
endif()

if ("$ENV{QNX_TARGET}" STREQUAL "")
    message(FATAL_ERROR "QNX_TARGET environment variable not set")
endif()

### Set default CMAKE_BUILD_TYPE to Release
# set(CMAKE_BUILD_TYPE Debug)

set(QNX_HOST "$ENV{QNX_HOST}")
set(QNX_TARGET "$ENV{QNX_TARGET}")

set(CMAKE_SYSROOT "${QNX_TARGET}")

#set(CMAKE_C_COMPILER ${QNX_HOST}/usr/bin/qcc)
#set(CMAKE_CXX_COMPILER ${QNX_HOST}/usr/bin/q++)
#set(CMAKE_ASM_COMPILER ${QNX_HOST}/usr/bin/qcc)
set(CMAKE_C_COMPILER ${QNX_HOST}/usr/bin/ntoaarch64-gcc)
set(CMAKE_CXX_COMPILER ${QNX_HOST}/usr/bin/ntoaarch64-g++)
set(CMAKE_ASM_COMPILER ${QNX_HOST}/usr/bin/ntoaarch64-gcc)

set(CMAKE_LINKER       "${QNX_HOST}/usr/bin/nto${CMAKE_SYSTEM_PROCESSOR}-ld"     CACHE PATH "QNX linker program" FORCE)
set(CMAKE_AR           "${QNX_HOST}/usr/bin/nto${CMAKE_SYSTEM_PROCESSOR}-ar"      CACHE PATH "QNX ar program" FORCE)
set(CMAKE_NM           "${QNX_HOST}/usr/bin/nto${CMAKE_SYSTEM_PROCESSOR}-nm"      CACHE PATH "QNX nm program" FORCE)
set(CMAKE_OBJCOPY      "${QNX_HOST}/usr/bin/nto${CMAKE_SYSTEM_PROCESSOR}-objcopy" CACHE PATH "QNX objcopy program" FORCE)
set(CMAKE_OBJDUMP      "${QNX_HOST}/usr/bin/nto${CMAKE_SYSTEM_PROCESSOR}-objdump" CACHE PATH "QNX objdump program" FORCE)
set(CMAKE_RANLIB       "${QNX_HOST}/usr/bin/nto${CMAKE_SYSTEM_PROCESSOR}-ranlib"  CACHE PATH "QNX ranlib program" FORCE)
set(CMAKE_STRIP        "${QNX_HOST}/usr/bin/nto${CMAKE_SYSTEM_PROCESSOR}-strip"   CACHE PATH "QNX strip program" FORCE)
set(CMAKE_SH           "${QNX_HOST}/usr/bin/ksh"   CACHE PATH "QNX shell program" FORCE)

#set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Vgcc_nto${CPUVARDIR} -fPIC -D_QNX_SOURCE -Wall ${EXTRA_C_FLAGS}" CACHE STRING "c_flags")
#set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Vgcc_nto${CPUVARDIR} -fPIC -std=c++14 -D_QNX_SOURCE -Wall ${EXTRA_C_FLAGS}" CACHE STRING "cxx_flags")
#set(CMAKE_ASM_FLAGS "${CMAKE_ASM_FLAGS} -Vgcc_nto${CPUVARDIR}" CACHE STRING "asm_flags")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fPIC -D_QNX_SOURCE -Wall ${EXTRA_C_FLAGS}" CACHE STRING "c_flags")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fPIC -std=c++14 -D_QNX_SOURCE -Wall ${EXTRA_C_FLAGS}" CACHE STRING "cxx_flags")
set(CMAKE_ASM_FLAGS "${CMAKE_ASM_FLAGS}" CACHE STRING "asm_flags")

# set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} ${EXTRA_CMAKE_LINKER_FLAGS}" CACHE STRING "exe_linker_flags")
# set(CMAKE_SHARED_LINKER_FLAGS "${CMAKE_SHARED_LINKER_FLAGS} ${EXTRA_CMAKE_LINKER_FLAGS}" CACHE STRING "so_linker_flags")
# set(CMAKE_C_FLAGS_INIT "-I${QNX_TARGET}/usr/include -I${QNX_TARGET}/usr/local/include -fPIC -D_QNX_SOURCE")
# set(CMAKE_CXX_FLAGS_INIT "-I${QNX_TARGET}/usr/include -I${QNX_TARGET}/usr/local/include -fPIC -std=c++14 -D_QNX_SOURCE -Wall")

set(CMAKE_C_FLAGS_DEBUG "-g")
set(CMAKE_C_FLAGS_RELEASE "-O3 -DNDEBUG")
set(CMAKE_C_FLAGS_RELWITHDEBINFO "-O2 -g")
set(CMAKE_C_FLAGS_MINSIZEREL "-Os -DNDEBUG")

set(CMAKE_CXX_FLAGS_DEBUG "-g -D_DEBUG")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG")
set(CMAKE_CXX_FLAGS_RELWITHDEBINFO "-O2 -g")
set(CMAKE_CXX_FLAGS_MINSIZEREL "-Os -DNDEBUG")


# set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -lsocket -lc -lfsnotify")
# set(CMAKE_SHARED_LINKER_FLAGS "${CMAKE_SHARED_LINKER_FLAGS} -lsocket -lc -lfsnotify")

include_directories(${QNX_TARGET}/usr/include)
link_directories(${QNX_TARGET}/${CPUVARDIR}/usr/lib)

message(STATUS "cxx flags: ${CMAKE_CXX_FLAGS}")
message(STATUS "c flags: ${CMAKE_C_FLAGS}")