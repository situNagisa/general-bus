find_package(nagisa REQUIRED)
find_package(stdexec REQUIRED)

add_library(gbus_esp INTERFACE)
add_library(gbus::esp ALIAS gbus_esp)

target_include_directories(gbus_esp INTERFACE
	"${CMAKE_CURRENT_SOURCE_DIR}/include"
)
target_compile_features(gbus_esp INTERFACE cxx_std_26)
target_link_libraries(gbus_esp INTERFACE
	nagisa::nagisa
	STDEXEC::stdexec
)

# 唯一声明处：既负责拉起 IDF 组件构建，也负责自动链接 idf::esp_driver_i2c
gbus_target_idf_components(gbus_esp INTERFACE
	esp_driver_i2c
	freertos
	esp_system
)
