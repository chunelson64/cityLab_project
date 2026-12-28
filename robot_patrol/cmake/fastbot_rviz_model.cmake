# RViz resolves the physical robot's published URDF through the ament index.
# Expose its canonical meshes in a private prefix for RViz only. This preserves
# the lab's installed packages and leaves the robot's link names and TF intact.
set(model_install_dir "share/${PROJECT_NAME}/rviz_model/share")
set(model_cache_dir "${CMAKE_CURRENT_BINARY_DIR}/fastbot_model_assets")
set(model_revision "411889511286470ee7b52fa8dfbfcbfe7ac09891")
set(model_source "https://api.bitbucket.org/2.0/repositories/theconstructcore/fastbot/src/${model_revision}/fastbot_description/onshape/assets")
file(MAKE_DIRECTORY "${model_cache_dir}")
find_package(fastbot_description QUIET)

function(install_fastbot_mesh filename digest)
  set(cached "${model_cache_dir}/${filename}")
  set(installed "${fastbot_description_DIR}/../onshape/assets/${filename}")
  if(fastbot_description_FOUND AND EXISTS "${installed}")
    file(SHA256 "${installed}" installed_digest)
    if(installed_digest STREQUAL digest)
      configure_file("${installed}" "${cached}" COPYONLY)
    endif()
  endif()
  # CMake skips the download when the existing file has the expected hash.
  file(DOWNLOAD "${model_source}/${filename}" "${cached}"
    EXPECTED_HASH "SHA256=${digest}" TLS_VERIFY ON TIMEOUT 90 INACTIVITY_TIMEOUT 30)
  install(FILES "${cached}" DESTINATION "${model_install_dir}/fastbot_description/onshape/assets")
endfunction()

install_fastbot_mesh(base_link.stl 178c355769fda6d57ed2502915c5658a13b0e631610f87187c37af44e3eac287)
install_fastbot_mesh(fastbot_motor.stl df743e6ff1db46cf6bd36ca0046e050496a74c8e871208a7699b77e765093e9b)
install_fastbot_mesh(lslidar_n10.stl 2ce594888b95dea00b06c7dc82ad0d860f00c08a903f6269ba29cb390f3aa13d)
install_fastbot_mesh(pololu_ball_caster.stl 2588073f699b14962135452c8b870aa7cdb598e63dd0efc0c3e371e28dca2361)
install_fastbot_mesh(raspicam.stl 5a790a7d406bf9b3016835b209c674e46af90238d7c17c9fde07f8ca662a993a)
install_fastbot_mesh(tire_d65x25_v1.stl 860e8a73c4ccfeeddc38f8ac7bd10e835d6745aeb7426c64f2f175a27908150b)
install_fastbot_mesh(wheel_d65x25_v1.stl 00795ce9db92252f953ecd02b717e5cc25d85dc87b9fbc882043cdce4877df1a)

file(WRITE "${model_cache_dir}/fastbot_description" "")
install(FILES "${model_cache_dir}/fastbot_description"
  DESTINATION "${model_install_dir}/ament_index/resource_index/packages")
