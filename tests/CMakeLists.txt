add_test(NAME MetalPhysicsEngine.Assets
    COMMAND "${CMAKE_COMMAND}"
        "-DASSET_DIR=$<TARGET_FILE_DIR:MetalPhysicsEngine>/assets"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/check_assets.cmake")

add_executable(GroundContactsTest ground_contacts.mm)
set_target_properties(GroundContactsTest PROPERTIES OBJCXX_STANDARD 17)
target_include_directories(GroundContactsTest PRIVATE "${PROJECT_SOURCE_DIR}/src")
target_link_libraries(GroundContactsTest PRIVATE "${METAL_FRAMEWORK}" "${FOUNDATION_FRAMEWORK}")
add_dependencies(GroundContactsTest MetalShaders)
add_test(NAME MetalPhysicsEngine.GroundContacts
    COMMAND GroundContactsTest "${METAL_LIBRARY}")
set_tests_properties(MetalPhysicsEngine.GroundContacts PROPERTIES SKIP_RETURN_CODE 77)
