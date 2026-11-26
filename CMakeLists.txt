# Versão mínima exigida do CMake para compilação com o ESP-IDF
cmake_minimum_required(VERSION 3.16.0)

# Inclui os scripts e funções essenciais de compilação fornecidos pelo ESP-IDF
include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# Define o nome do projeto
project(sistema_cancela_vagas)
