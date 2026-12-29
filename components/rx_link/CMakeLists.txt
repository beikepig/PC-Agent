set(srcs "src/rx_link.c")
set(include_dirs "include")
set(priv_include_dirs "")
set(requires "agent_protocol" "rx_session" "rx_audio" "rx_pair" "rx_usb")

idf_component_register(
    SRCS ${srcs}
    INCLUDE_DIRS ${include_dirs}
    PRIV_INCLUDE_DIRS ${priv_include_dirs}
    REQUIRES ${requires}
)

target_compile_features(${COMPONENT_LIB} PRIVATE c_std_11)
