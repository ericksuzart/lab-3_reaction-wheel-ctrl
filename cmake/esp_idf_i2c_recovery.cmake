# O ESP-IDF 5.5.3 libera os pinos antes de reiniciar o I2C. Com o motor ligado,
# a recuperação pode disparar interrupções sem fim e o watchdog do núcleo 0.
# A ordem de recuperação acompanha a correção upstream:
# https://github.com/espressif/esp-idf/blob/master/components/esp_driver_i2c/i2c_master.c
# Na transação síncrona, mascarar também o erro na ISR permite que a task
# seja retomada para concluir o STOP ou recuperar o periférico travado.
if(NOT CMAKE_SCRIPT_MODE_FILE)
    idf_component_get_property(i2c_component_dir esp_driver_i2c COMPONENT_DIR)
    set(I2C_SOURCE_PATH "${i2c_component_dir}/i2c_master.c")
    set(I2C_PATCHED_PATH "${CMAKE_BINARY_DIR}/i2c_recovery/i2c_master.c")
endif()

file(READ "${I2C_SOURCE_PATH}" i2c_source)
set(before_reset [=[    //to reset the I2C hw module, we need re-enable the hw
    if (clear_bus) {
        ret = s_i2c_master_clear_bus(i2c_master->base);
    }
]=])
set(after_filter [=[    i2c_ll_master_set_filter(hal->dev, filter_cfg);
#else]=])
string(FIND "${i2c_source}" "${before_reset}" before_position)
string(FIND "${i2c_source}" "${after_filter}" after_position)
if(before_position LESS 0 OR after_position LESS 0)
    message(FATAL_ERROR "O driver I2C mudou: revisar a correção de recuperação antes de compilar.")
endif()
string(REPLACE "${before_reset}"
    "    // Reiniciar e mascarar interrupções antes de reconectar os pinos.\n"
    i2c_source "${i2c_source}")
string(REPLACE "${after_filter}" [=[    i2c_ll_master_set_filter(hal->dev, filter_cfg);
    if (clear_bus) {
        ret = s_i2c_master_clear_bus(i2c_master->base);
    }
#else]=] i2c_source "${i2c_source}")
set(before_isr_clear [=[    i2c_ll_get_intr_mask(hal->dev, &int_mask);
    i2c_ll_clear_intr_mask(hal->dev, int_mask);]=])
string(FIND "${i2c_source}" "${before_isr_clear}" isr_position)
if(isr_position LESS 0)
    message(FATAL_ERROR "A ISR do driver I2C mudou: revisar a proteção contra interrupções repetidas.")
endif()
string(REPLACE "${before_isr_clear}" [=[    i2c_ll_get_intr_mask(hal->dev, &int_mask);
    if (!i2c_master->async_trans) {
        // Um erro persistente não pode impedir a task de enviar STOP e recuperar o barramento.
        const uint32_t errors = int_mask & (I2C_LL_INTR_NACK | I2C_LL_INTR_TIMEOUT | I2C_LL_INTR_ARBITRATION);
        i2c_ll_disable_intr_mask(hal->dev, errors);
    }
    i2c_ll_clear_intr_mask(hal->dev, int_mask);]=] i2c_source "${i2c_source}")
get_filename_component(patched_dir "${I2C_PATCHED_PATH}" DIRECTORY)
file(MAKE_DIRECTORY "${patched_dir}")
file(WRITE "${I2C_PATCHED_PATH}" "${i2c_source}")

if(NOT CMAKE_SCRIPT_MODE_FILE)
    idf_component_get_property(i2c_library esp_driver_i2c COMPONENT_LIB)
    get_target_property(i2c_sources ${i2c_library} SOURCES)
    list(FIND i2c_sources "${I2C_SOURCE_PATH}" source_position)
    if(source_position LESS 0)
        message(FATAL_ERROR "Fonte do driver I2C não encontrado no componente.")
    endif()
    list(REMOVE_ITEM i2c_sources "${I2C_SOURCE_PATH}")
    list(APPEND i2c_sources "${I2C_PATCHED_PATH}")
    set_property(TARGET ${i2c_library} PROPERTY SOURCES "${i2c_sources}")
    target_include_directories(${i2c_library} PRIVATE "${i2c_component_dir}")
endif()
