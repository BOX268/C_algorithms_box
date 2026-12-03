# this file builds all unit tests executables

cmake_minimum_required(VERSION 3.10.0)


set(EXEC_PREFIX test_)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)



# dbscan test
set(SUBPROJECT_NAME "${EXEC_PREFIX}cab_dbscan")
message(DEBUG ${SUBPROJECT_NAME})

add_executable(${SUBPROJECT_NAME})

target_link_libraries(${SUBPROJECT_NAME}
	PRIVATE ${CMAKE_PROJECT_NAME}
)

target_include_directories(${SUBPROJECT_NAME} PRIVATE

	${CMAKE_SOURCE_DIR}/inc/
	${CMAKE_SOURCE_DIR}/test/inc/

	# add cglm library as single header
	${CMAKE_SOURCE_DIR}/cglm/include/

	${CMAKE_SOURCE_DIR}/C_structures_box/inc/
	${CMAKE_SOURCE_DIR}/C_structures_box/inc/gen/

)


target_sources(${SUBPROJECT_NAME} PRIVATE

	${CMAKE_SOURCE_DIR}/src/cab_dbscan.c
	${CMAKE_SOURCE_DIR}/test/src/test_dbscan.c
)
