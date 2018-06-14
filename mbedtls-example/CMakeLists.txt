add_executable(encdecstr src/encdecstr.c)
target_link_libraries(encdecstr mbedcrypto)

add_executable(pk_verify src/pk_verify.c)
target_link_libraries(pk_verify mbedcrypto mbedtls)

add_executable(pk_sign src/pk_sign.c)
target_link_libraries(pk_sign mbedcrypto mbedtls)

