cmake_minimum_required(VERSION 3.5...3.29 FATAL_ERROR)

project(ZividCppSamples)

set(CMAKE_MODULE_PATH
    ${CMAKE_MODULE_PATH}
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/3rd-party
)
include(CompilerOptions)

set(CMAKE_MAP_IMPORTED_CONFIG_MINSIZEREL "MinSizeRel;Release;")
set(CMAKE_MAP_IMPORTED_CONFIG_RELWITHDEBINFO "RelWithDebInfo;Release;")

set(ZIVID_VERSION 2.13.0)

if(MSVC)
    add_compile_options("/utf-8")
endif()

option(USE_EIGEN3 "Enable samples which depend on Eigen 3" ON)
option(USE_OPENCV "Enable samples which depend on OpenCV" ON)
option(USE_PCL "Enable samples which depend on Point Cloud Library (PCL)" ON)
option(USE_GENTL "Enable samples which depend on GenTL" OFF)
option(USE_HALCON "Enable samples which depend on Halcon" OFF)
option(USE_CUDA "Enable samples which depend on CUDA" OFF)
option(USE_OPENCV_CUDA "Enable samples which depend on OpenCV CUDA extensions" OFF)
option(USE_DLPACK "Enable samples which depend on DLPack headers" OFF)
option(USE_C_API "Enable the C API library and the sample that uses it" ON)

set(SAMPLES
    Applications/Basic/Visualization/CaptureAndVisualizeNormals
    Applications/Basic/Visualization/CaptureFromFileCameraVis3D
    Applications/Basic/Visualization/CaptureVis3D
    Applications/Basic/Visualization/CaptureWritePCLVis3D
    Applications/Basic/Visualization/ProjectImageStartAndStop
    Applications/Basic/Visualization/ReadPCLVis3D
    Applications/Basic/FileFormats/ConvertZDF
    Applications/Basic/FileFormats/ReadIterateZDF
    Applications/Advanced/Barcode/LiveBarcodeReader
    Applications/Advanced/CaptureUndistort2D
    Applications/Advanced/CreateDepthMap
    Applications/Advanced/Downsample
    Camera/InfoUtilOther/ExploreSettingsMetaData
    Applications/Advanced/GammaCorrection
    Applications/Advanced/MaskPointCloud
    Applications/Advanced/Projector/ProjectAndFindMarker
    Applications/Advanced/Projector/ReadProjectAndCaptureImage
    Applications/Advanced/Projector/ReprojectPoints
    Applications/Advanced/ROI/ROIBoxViaArucoMarker
    Applications/Advanced/ROI/ROIBoxViaCheckerboard
    Applications/Advanced/Stitching/StitchViaLocalPointCloudRegistration
    Applications/Advanced/Stitching/StitchContinuouslyRotatingObject
    Applications/Advanced/Stitching/StitchUsingRobotMountedCamera
    Applications/Advanced/Transform/TransformPointCloudViaArucoMarker
    Applications/Advanced/Transform/TransformPointCloudViaCheckerboard
    Applications/Advanced/Transform/TransformPointCloudFromMillimetersToMeters
    Applications/Advanced/Visualization/CaptureVis3DInLoop
    Applications/Advanced/Visualization/CaptureVis3DInLoopWithKeypressExit
    Applications/Advanced/Cuda/CaptureAndConvertImageWithOpenCVOnCuda
    Applications/Advanced/Cuda/CaptureAndConvertToDlpackTensorOnCuda
    Applications/Advanced/HandEyeCalibration/HandEyeCalibration
    Applications/Advanced/HandEyeCalibration/UtilizeHandEyeCalibration
    Applications/Advanced/HandEyeCalibration/PoseConversions
    Applications/Advanced/MultiCamera/MultiCameraCalibration
    Applications/Advanced/MultiCamera/MultiCameraCalibrationFromZDF
    Applications/Advanced/MultiCamera/StitchByTransformation
    Applications/Advanced/MultiCamera/StitchByTransformationFromZDF
    Camera/Basic/Capture
    Camera/Basic/Connect
    Camera/Basic/CaptureFromFileCamera
    Camera/Basic/CaptureWithSettingsFromYML
    Camera/Basic/CaptureHDRCompleteSettings
    Camera/Basic/CreateFileCameraFromZDFWithDiagnostics
    Camera/Advanced/AllocateMemoryForPointCloudData
    Camera/Advanced/Barcode/BarcodeDetectorAndDecoder
    Camera/Advanced/Capture2DAnd3D
    Camera/Advanced/CaptureAndPrintNormals
    Camera/Advanced/CaptureHalconViaGenICam
    Camera/Advanced/CaptureHalconViaZivid
    Camera/Advanced/CaptureViaGenICam
    Camera/Advanced/MultiCamera/MultiCameraCaptureSequentially
    Camera/Advanced/MultiCamera/MultiCameraCaptureSequentiallyWithInterleavedProcessing
    Camera/Advanced/MultiCamera/MultiCameraCaptureInParallel
    Camera/InfoUtilOther/Network/AutomaticNetworkConfigurationForCameras
    Camera/InfoUtilOther/CameraInfo
    Camera/InfoUtilOther/CameraUserData
    Camera/InfoUtilOther/CaptureWithDiagnostics
    Camera/InfoUtilOther/CheckHealth
    Camera/InfoUtilOther/FirmwareUpdater
    Camera/InfoUtilOther/FrameInfo
    Camera/InfoUtilOther/GetCameraIntrinsics
    Camera/InfoUtilOther/MeasureSceneConditions
    Camera/InfoUtilOther/Network/NetworkConfiguration
    Camera/InfoUtilOther/SettingsInfo
    Camera/InfoUtilOther/Warmup
    Camera/InfoUtilOther/ZividBenchmark
    Camera/Maintenance/CollectSupportBundle
    Camera/Maintenance/CorrectCameraInField
    Camera/Maintenance/ResetCameraInField
    Camera/Maintenance/VerifyCameraInField
    Camera/Maintenance/VerifyCameraInFieldFromZDF
)

set(Eigen3_DEPENDING
    PoseConversions
    ROIBoxViaArucoMarker
    ROIBoxViaCheckerboard
    StitchByTransformation
    StitchByTransformationFromZDF
    StitchViaLocalPointCloudRegistration
    StitchContinuouslyRotatingObject
    StitchUsingRobotMountedCamera
    UtilizeHandEyeCalibration
)
set(PCL_DEPENDING
    Capture2DAnd3D
    CaptureAndVisualizeNormals
    CaptureWritePCLVis3D
    ReadPCLVis3D
)
set(OpenCV_DEPENDING
    AllocateMemoryForPointCloudData
    LiveBarcodeReader
    Capture2DAnd3D
    CaptureAndConvertImageWithOpenCVOnCuda
    CaptureUndistort2D
    CreateDepthMap
    GammaCorrection
    MaskPointCloud
    ProjectAndFindMarker
    ReprojectPoints
    ReadProjectAndCaptureImage
    TransformPointCloudViaArucoMarker
    TransformPointCloudViaCheckerboard
)
set(Visualization_DEPENDING
    CreateDepthMap
    CaptureFromFileCameraVis3D
    CaptureUndistort2D
    CaptureVis3D
    CaptureVis3DInLoop
    CaptureVis3DInLoopWithKeypressExit
    CaptureWritePCLVis3D
    Downsample
    MaskPointCloud
    ROIBoxViaArucoMarker
    ROIBoxViaCheckerboard
    StitchByTransformation
    StitchByTransformationFromZDF
    StitchContinuouslyRotatingObject
    StitchViaLocalPointCloudRegistration
    StitchUsingRobotMountedCamera
)
set(Clipp_DEPENDING
    AutomaticNetworkConfigurationForCameras
    CameraUserData
    Capture2DAnd3D
    CaptureFromFileCamera
    CaptureFromFileCameraVis3D
    CaptureViaGenICam
    CaptureWithSettingsFromYML
    CaptureWritePCLVis3D
    Connect
    ConvertZDF
    GammaCorrection
    HandEyeCalibration
    MultiCameraCalibration
    MultiCameraCalibrationFromZDF
    ReadPCLVis3D
    StitchByTransformation
    StitchByTransformationFromZDF
    StitchContinuouslyRotatingObject
    StitchUsingRobotMountedCamera
    Warmup
    ZividBenchmark
)
set(GenTL_DEPENDING CaptureViaGenICam)
set(Thread_DEPENDING
    Capture2DAnd3D
    CaptureVis3DInLoop
    CaptureVis3DInLoopWithKeypressExit
    MultiCameraCaptureSequentially
    MultiCameraCaptureInParallel
    MultiCameraCaptureSequentiallyWithInterleavedProcessing
    ZividBenchmark
)
set(Halcon_DEPENDING
    CaptureHalconViaGenICam
    CaptureHalconViaZivid
)
set(CUDA_DEPENDING
    CaptureAndConvertImageWithOpenCVOnCuda
    CaptureAndConvertToDlpackTensorOnCuda
)
set(DLPACK_DEPENDING CaptureAndConvertToDlpackTensorOnCuda)

find_package(Zivid ${ZIVID_VERSION} COMPONENTS Core REQUIRED)
find_package(Threads REQUIRED)

macro(disable_samples DEPENDENCY_NAME)
    message("${DEPENDENCY_NAME} samples have been disabled:")
    foreach(SAMPLE ${SAMPLES})
        get_filename_component(SAMPLE_NAME ${SAMPLE} NAME)
        set(DEPENDENCY_LIST "${DEPENDENCY_NAME}_DEPENDING")
        if(${SAMPLE_NAME} IN_LIST ${DEPENDENCY_LIST})
            message("  - ${SAMPLE}")
            list(REMOVE_ITEM SAMPLES ${SAMPLE})
        endif()
    endforeach()
    if(WIN32 AND "${DEPENDENCY_NAME}" STREQUAL "CUDA")
        message("Note: CUDA-dependent samples are not supported on Windows")
    endif()
endmacro()

if(USE_EIGEN3)
    set(EIGEN3_INCLUDE_DIR
        ""
        CACHE PATH
        "Path to the root directory of your Eigen3 installation (the folder containing Eigen/Core, Eigen/Dense etc.)"
    )
    if(NOT EIGEN3_INCLUDE_DIR)
        message(
            FATAL_ERROR
            "Please point EIGEN3_INCLUDE_DIR to the root directory of your Eigen3 installation (the folder containing Eigen/Core, Eigen/Dense etc.), or disable the Eigen samples (-DUSE_EIGEN3=OFF)."
        )
    else()
        if(NOT IS_DIRECTORY "${EIGEN3_INCLUDE_DIR}/Eigen")
            message(
                FATAL_ERROR
                "EIGEN3_INCLUDE_DIR was set to ${EIGEN3_INCLUDE_DIR}, which is not a valid Eigen 3 directory. Please correct this, or disable the Eigen samples (-DUSE_EIGEN3=OFF)."
            )
        endif()
    endif()
else()
    disable_samples("Eigen3")
endif()

if(USE_PCL)
    find_package(PCL 1.2)
    if(NOT PCL_FOUND)
        message(
            FATAL_ERROR
            "Point Cloud Library (PCL) not found. Please point PCL_DIR to the directory of your PCL installation (containing the file PCLConfig.cmake), or disable the PCL samples with -DUSE_PCL=OFF."
        )
    endif()
else()
    disable_samples("PCL")
endif()

if(USE_OPENCV)
    set(OPENCV_COMMON_MODULES
        core
        highgui
        calib3d
    )
    if(USE_OPENCV_CUDA)
        list(
            APPEND OPENCV_COMMON_MODULES
            cudaarithm
            cudaimgproc
        )
    endif()
    find_package(OpenCV 4.1.0 COMPONENTS ${OPENCV_COMMON_MODULES})
    if(NOT OpenCV_FOUND)
        message(
            FATAL_ERROR
            "OpenCV not found. Please point OpenCV_DIR to the directory of your OpenCV installation (containing the file OpenCVConfig.cmake), or disable the OpenCV samples  with -DUSE_OPENCV=OFF."
        )
    endif()
else()
    disable_samples("OpenCV")
endif()

if(USE_GENTL)
    find_package(Zivid ${ZIVID_VERSION} COMPONENTS GenTLProducer REQUIRED)
    if(NOT TARGET Zivid::GenTLProducer)
        message(
            FATAL_ERROR
            "Zivid GenTLProducer not found. Please install it together with the Zivid SDK, or disable the GenTL samples with -DUSE_GENTL=OFF."
        )
    endif()
else()
    disable_samples("GenTL")
endif()

if(USE_HALCON)
    if(DEFINED ENV{HALCONROOT} AND NOT $ENV{HALCONROOT} STREQUAL "")
        message(
            "Using HALCONROOT "
            $ENV{HALCONROOT}
        )
        string(
            REGEX REPLACE "\\\\"
            "/"
            HALCONROOT
            $ENV{HALCONROOT}
        )
    endif()
    find_package(Halcon REQUIRED)
    if(NOT HALCON_FOUND)
        message(
            FATAL_ERROR
            "Halcon not found. Please install Halcon and make sure the key environmental variables HALCONARCH and HALCONROOT are set, or disable the Halcon samples  with -DUSE_HALCON=OFF."
        )
    endif()
    find_package(HDevEngine REQUIRED)
else()
    disable_samples("Halcon")
endif()

if(USE_CUDA)
    find_package(CUDAToolkit REQUIRED)
    enable_language(CUDA)
else()
    disable_samples("CUDA")
endif()

if(USE_DLPACK)
    set(DLPACK_INCLUDE_DIR
        ""
        CACHE PATH
        "Path to the root include directory of your DLPack installation (the folder containing dlpack/dlpack.h)"
    )
    if(NOT DLPACK_INCLUDE_DIR OR NOT EXISTS "${DLPACK_INCLUDE_DIR}/dlpack/dlpack.h")
        message(
            FATAL_ERROR
            "Please point DLPACK_INCLUDE_DIR to the root include directory of your DLPack installation (the folder containing dlpack/dlpack.h), or disable the DLPack samples (-DUSE_DLPACK=OFF)."
        )
    endif()
else()
    disable_samples("DLPACK")
endif()

message(STATUS "All samples: ${SAMPLES}")

if(WIN32)
    set(ZIVID_SAMPLE_DATA_DIR "$ENV{PROGRAMDATA}/Zivid")
elseif(UNIX)
    set(ZIVID_SAMPLE_DATA_DIR "/usr/share/Zivid/data")
else()
    message(FATAL_ERROR "Unsupported operating system")
endif()
file(
    TO_CMAKE_PATH
    "${ZIVID_SAMPLE_DATA_DIR}"
    ZIVID_SAMPLE_DATA_DIR
)

set(SAMPLE_NAMES_LIST_FILE "${CMAKE_BINARY_DIR}/SampleNames.txt")
file(REMOVE ${SAMPLE_NAMES_LIST_FILE})
foreach(SAMPLE ${SAMPLES})
    get_filename_component(SAMPLE_NAME ${SAMPLE} NAME)

    file(APPEND "${SAMPLE_NAMES_LIST_FILE}" ${SAMPLE}\n)

    add_executable(${SAMPLE_NAME} ${SAMPLE}/${SAMPLE_NAME}.cpp)

    target_link_libraries(${SAMPLE_NAME} Zivid::Core)

    target_compile_definitions(${SAMPLE_NAME} PRIVATE ZIVID_SAMPLE_DATA_DIR="${ZIVID_SAMPLE_DATA_DIR}")

    if(${SAMPLE_NAME} IN_LIST Visualization_DEPENDING)
        target_link_libraries(${SAMPLE_NAME} Zivid::Visualization)
    endif()

    if(${SAMPLE_NAME} IN_LIST Eigen3_DEPENDING)
        target_include_directories(${SAMPLE_NAME} SYSTEM PRIVATE ${EIGEN3_INCLUDE_DIR})
    endif()

    if(${SAMPLE_NAME} IN_LIST PCL_DEPENDING)
        target_link_libraries(${SAMPLE_NAME} ${PCL_LIBRARIES})
        target_include_directories(${SAMPLE_NAME} SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
    endif()

    if(${SAMPLE_NAME} IN_LIST OpenCV_DEPENDING)
        target_link_libraries(${SAMPLE_NAME} ${OpenCV_LIBS})

        # Due to a known bug in OpenCV (https://github.com/opencv/opencv/issues/20822) we use this to set timeout for
        # calls to cv::waitKey(). Intended to be used by automated tests.
        set(CI_WAITKEY_TIMEOUT_IN_MS "0" CACHE STRING "Timeout for cv::waitKey() in milliseconds")
        target_compile_definitions(${SAMPLE_NAME} PRIVATE "CI_WAITKEY_TIMEOUT_IN_MS=${CI_WAITKEY_TIMEOUT_IN_MS}")
    endif()

    if(${SAMPLE_NAME} IN_LIST Clipp_DEPENDING)
        target_include_directories(${SAMPLE_NAME} SYSTEM PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/3rd-party/clipp/include)
    endif()

    if(${SAMPLE_NAME} IN_LIST GenTL_DEPENDING)
        target_link_libraries(${SAMPLE_NAME} Zivid::GenTLProducer)
        target_include_directories(${SAMPLE_NAME} SYSTEM PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/3rd-party/GenTL/include)
    endif()

    if(${SAMPLE_NAME} IN_LIST Thread_DEPENDING)
        target_link_libraries(${SAMPLE_NAME} Threads::Threads)
    endif()

    if(${SAMPLE_NAME} IN_LIST CUDA_DEPENDING)
        target_link_libraries(${SAMPLE_NAME} CUDA::cudart_static)
    endif()

    if(${SAMPLE_NAME} IN_LIST DLPACK_DEPENDING)
        target_include_directories(${SAMPLE_NAME} SYSTEM PRIVATE ${DLPACK_INCLUDE_DIR})
    endif()

    if(${SAMPLE_NAME} IN_LIST Halcon_DEPENDING)
        target_link_libraries(
            ${SAMPLE_NAME}
            ${HALCON_LIBS}
            ${HDEVENGINE_LIBS}
        )
        target_include_directories(
            ${SAMPLE_NAME}
            PUBLIC
                ${HALCON_INC_DIRS}
                ${HDEVENGINE_INC_DIRS}
                include
        )
    endif()

    if(WARNINGS AND "${CMAKE_CXX_COMPILER_ID}" STREQUAL "Clang" AND "${SAMPLE_NAME}" STREQUAL "CaptureViaGenICam")
        # The CaptureViaGenICam sample increments raw pointers into buffers with known lengths
        # This warning was added in clang version 16.
        if("${CMAKE_CXX_COMPILER_VERSION}" VERSION_GREATER_EQUAL 16)
            target_compile_options(CaptureViaGenICam PRIVATE "-Wno-unsafe-buffer-usage")
        endif()
    endif()
endforeach()

target_compile_definitions(ZividBenchmark PRIVATE OS_NAME=\"${CMAKE_SYSTEM_NAME}\")

if(USE_C_API)
    add_subdirectory(C_API)
endif()
