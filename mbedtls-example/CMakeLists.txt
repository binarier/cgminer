add_executable(encdecstr src/encdecstr.c)
target_link_libraries(encdecstr mbedcrypto)

add_executable(ecdsa src/ecdsa.c)
target_link_libraries(ecdsa mbedcrypto mbedtls)
