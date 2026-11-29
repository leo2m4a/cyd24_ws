# Wrapper component: JPEGDEC source is the git submodule in ./JPEGDEC
# (upstream CMakeLists pulls in arduino-esp32/esp-dsp, which this project doesn't use)
idf_component_register(SRCS "JPEGDEC/src/JPEGDEC.cpp"
                       INCLUDE_DIRS "JPEGDEC/src")
