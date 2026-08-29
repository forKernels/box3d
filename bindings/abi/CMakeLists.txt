# The ABI probe reports the layouts the compiler actually chose. It must be
# built by the SAME compiler and options as the library the bindings will load,
# otherwise it validates the wrong ABI.
add_executable(abi_probe abi_probe.c)
target_link_libraries(abi_probe PRIVATE box3d)
set_target_properties(abi_probe PROPERTIES C_STANDARD 11)
