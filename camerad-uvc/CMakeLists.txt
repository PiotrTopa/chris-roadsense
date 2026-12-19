# camerad-uvc: a standard USB camera (UVC, MJPEG) -> frame ring. Needs libjpeg (libjpeg-turbo) and the V4L2 headers.
add_executable(camerad-uvc main.cc)
target_link_libraries(camerad-uvc PRIVATE roadsense_ipc JPEG::JPEG)
install(TARGETS camerad-uvc RUNTIME DESTINATION bin)
