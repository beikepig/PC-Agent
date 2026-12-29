idf_component_register(
    SRCS "src/rx_pair.c"
    INCLUDE_DIRS "include"
    # journal 类型与 §CRC-R 恢复算法与 TX 侧同源（协议禁止第二套恢复逻辑）。
    # 用 REQUIRES 而非 PRIV_REQUIRES：tx_bond.h 在公开头 rx_pair.h 中被包含，
    # 依赖方（rx_link / main）也必须能看到它。
    REQUIRES agent_protocol tx_core
)
