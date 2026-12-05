cmake_minimum_required(VERSION 3.10.0)
project(CAB VERSION 0.1.0 LANGUAGES C)

option(DEBUG "enable compiler debug flags and a DEBUG preprocessor definition" OFF)

set(CMAKE_MESSAGE_LOG_LEVEL "DEBUG")
set(CAB_COMPILER_FLAGS "-Wall -Wextra -Wno-unused-parameter -u _printf_float")
if (DEBUG)
	message("\n###############################\n### debugging configuration ###\n###############################\n")
	# not to be mistaken with CAB_COMPILER_FLAGS
	set(CAB_COMPILER_FLAGS_VARIABLE "-g")
else()
	message("\n###############################\n### release   configuration ###\n###############################\n")
	# not to be mistaken with CAB_COMPILER_FLAGS
	set(CAB_COMPILER_FLAGS_VARIABLE "")
endif()

set(CMAKE_C_FLAGS  "${CMAKE_C_FLAGS} ${CAB_COMPILER_FLAGS_VARIABLE} ${CAB_COMPILER_FLAGS}")
message("compiler flags : ${CMAKE_C_FLAGS}")

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

set(CMAKE_PROJECT_NAME cab)
add_library(${CMAKE_PROJECT_NAME} STATIC)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE

	${CMAKE_SOURCE_DIR}/inc/
	${CMAKE_SOURCE_DIR}/cglm/include/
	${CMAKE_SOURCE_DIR}/C_structures_box/inc/
	${CMAKE_SOURCE_DIR}/C_structures_box/inc/gen/

)


target_sources(${CMAKE_PROJECT_NAME} PRIVATE

	${CMAKE_SOURCE_DIR}/src/cab_datatypes.c
	${CMAKE_SOURCE_DIR}/src/cab_dbscan.c

)

add_subdirectory("${CMAKE_SOURCE_DIR}/test/" "${CMAKE_SOURCE_DIR}/build/test/")
#add_subdirectory("${CMAKE_SOURCE_DIR}/C_structures_box/")

target_link_libraries(${CMAKE_PROJECT_NAME} m)
target_link_libraries(${CMAKE_PROJECT_NAME} csb)



