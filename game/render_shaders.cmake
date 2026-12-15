# Compile Shader Model 5 bytecode with the Windows SDK at build time.
function(cg_render_shaders target)
    set(shader_dir "${CMAKE_CURRENT_FUNCTION_LIST_DIR}")
    set(generated "${CMAKE_CURRENT_BINARY_DIR}/${target}_shaders")
    file(MAKE_DIRECTORY "${generated}")

    if(CMAKE_VS_WINDOWS_TARGET_PLATFORM_VERSION)
        set(sdk_version "${CMAKE_VS_WINDOWS_TARGET_PLATFORM_VERSION}")
    else()
        string(REGEX REPLACE "[/\\\\]+$" "" sdk_version "$ENV{WindowsSDKVersion}")
    endif()
    cmake_host_system_information(RESULT kits QUERY WINDOWS_REGISTRY "HKLM/SOFTWARE/Microsoft/Windows Kits/Installed Roots" VALUE "KitsRoot10")
    file(GLOB sdk_bins LIST_DIRECTORIES true "${kits}/bin/*/x64")
    list(SORT sdk_bins COMPARE NATURAL ORDER DESCENDING)
    find_program(CG_FXC fxc
        HINTS "${kits}/bin/${sdk_version}/x64" ${sdk_bins}
        DOC "Windows SDK Shader Model 5 compiler")
    if(NOT CG_FXC)
        message(FATAL_ERROR "fxc.exe is required to build embedded shaders. Install the Windows 10/11 SDK or set CG_FXC.")
    endif()

    foreach(entry sceneVS shadowVS scenePS fullVS skyPS hudPS overlayVS overlayPS)
        if(entry MATCHES "VS$")
            set(profile vs_5_0)
        else()
            set(profile ps_5_0)
        endif()
        set(bytecode "${generated}/${entry}.inc")
        add_custom_command(OUTPUT "${bytecode}"
            COMMAND "${CG_FXC}" /nologo /WX /O3 /Qstrip_reflect /T "${profile}" /E "${entry}"
                /Fh "${bytecode}" /Vn "cg_${entry}" "${shader_dir}/render_scene.hlsl"
            DEPENDS "${shader_dir}/render_scene.hlsl"
            VERBATIM)
        target_sources(${target} PRIVATE "${bytecode}")
    endforeach()
    target_sources(${target} PRIVATE "${shader_dir}/renderer.cpp")
    target_include_directories(${target} PRIVATE "${generated}")
    target_link_libraries(${target} PRIVATE d3d11 dxgi gdi32)
endfunction()
