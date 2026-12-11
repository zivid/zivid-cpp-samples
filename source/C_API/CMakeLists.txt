enable_language(C)

include(GenerateExportHeader)

add_library(
    ZividCoreCAPI
    SHARED
    ZividCoreCAPI/ZividCoreCAPI.cpp
    ZividCoreCAPI/ZividCoreCAPIDLPack.cpp
)
set_target_properties(
    ZividCoreCAPI
    PROPERTIES
        CXX_VISIBILITY_PRESET
            hidden
        VISIBILITY_INLINES_HIDDEN
            ON
)
generate_export_header(
    ZividCoreCAPI
    BASE_NAME ZIVID_CORECAPI
    EXPORT_FILE_NAME ${CMAKE_CURRENT_BINARY_DIR}/include/Zivid/CoreCAPI/ZividCoreCAPIExport.h
)
target_include_directories(
    ZividCoreCAPI
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/ZividCoreCAPI/include/public
        ${CMAKE_CURRENT_BINARY_DIR}/include
)
target_include_directories(ZividCoreCAPI PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/ZividCoreCAPI/include/private)
target_link_libraries(ZividCoreCAPI PRIVATE Zivid::Core)
target_include_directories(ZividCoreCAPI SYSTEM PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../3rd-party/dlpack/include)
target_link_libraries(ZividCoreCAPI PRIVATE ${CMAKE_DL_LIBS})
if(
    WARNINGS
    AND "${CMAKE_CXX_COMPILER_ID}"
        STREQUAL
        "Clang"
    AND "${CMAKE_CXX_COMPILER_VERSION}"
        VERSION_GREATER_EQUAL
        16
)
    # The C API receives buffers from C as a raw pointer and a count, which is all a C caller can give
    target_compile_options(ZividCoreCAPI PRIVATE "-Wno-unsafe-buffer-usage")
endif()

set(C_API_SAMPLE C_API/SingleCaptureCAPI)
get_filename_component(C_API_SAMPLE_NAME ${C_API_SAMPLE} NAME)
file(APPEND "${SAMPLE_NAMES_LIST_FILE}" ${C_API_SAMPLE}\n)

add_executable(${C_API_SAMPLE_NAME} ${C_API_SAMPLE_NAME}/${C_API_SAMPLE_NAME}.c)
target_link_libraries(${C_API_SAMPLE_NAME} PRIVATE ZividCoreCAPI)
if(NOT WIN32)
    target_link_libraries(${C_API_SAMPLE_NAME} PRIVATE m)
endif()
target_compile_definitions(${C_API_SAMPLE_NAME} PRIVATE ZIVID_SAMPLE_DATA_DIR="${ZIVID_SAMPLE_DATA_DIR}")
set_target_properties(
    ${C_API_SAMPLE_NAME}
    ZividCoreCAPI
    PROPERTIES
        C_STANDARD
            11
        C_STANDARD_REQUIRED
            ON
        RUNTIME_OUTPUT_DIRECTORY
            ${CMAKE_BINARY_DIR}
        LIBRARY_OUTPUT_DIRECTORY
            ${CMAKE_BINARY_DIR}
        ARCHIVE_OUTPUT_DIRECTORY
            ${CMAKE_BINARY_DIR}
)
