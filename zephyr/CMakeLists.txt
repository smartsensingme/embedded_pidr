# Copyright (c) 2026 Smart Sensing
# SPDX-License-Identifier: MIT
#
# Native Zephyr RTOS module integration for embedded_pidr.
# Keeps include/ and src/ 100% pure ISO C99 with zero Zephyr/CMSIS headers
# or compiler section attributes.

if(CONFIG_EMBEDDED_PIDR)

set(PIDR_ROOT_DIR "${CMAKE_CURRENT_LIST_DIR}/..")

set(PIDR_CORE_RT_SOURCES
  "${PIDR_ROOT_DIR}/src/pidr_update.c"
  "${PIDR_ROOT_DIR}/src/pidr_pid_core.c"
  "${PIDR_ROOT_DIR}/src/pidr_resonator_core.c"
  "${PIDR_ROOT_DIR}/src/pidr_anti_windup.c"
)

set(PIDR_CORE_FLASH_SOURCES
  "${PIDR_ROOT_DIR}/src/pidr_prepare.c"
  "${PIDR_ROOT_DIR}/src/pidr_lifecycle.c"
  "${PIDR_ROOT_DIR}/src/pidr_diagnostics.c"
)

zephyr_include_directories("${PIDR_ROOT_DIR}/include")

zephyr_library_named(embedded_pidr)
zephyr_library_sources(
  ${PIDR_CORE_FLASH_SOURCES}
  ${PIDR_CORE_RT_SOURCES}
)

# Preserve strict ISO C99 diagnostics and IEEE-754 semantics locally on the
# library without overriding global FPU or optimization flags of the application.
zephyr_library_compile_options(
  -std=c99
  -Wall
  -Wextra
  -Wpedantic
)

# ---------------------------------------------------------------------------
# Helper: validate that a candidate memory region is executable and safe
# ---------------------------------------------------------------------------
function(_pidr_validate_exec_region region_name dt_node_path)
  string(TOUPPER "${region_name}" _reg_upper)

  # Explicitly reject known non-executable or Flash regions.
  if(_reg_upper MATCHES "^(FLASH|ROM|DTCM|DTCM0|BKPSRAM|BACKUP_SRAM|BACKUP_RAM|BKP_SRAM)$")
    message(FATAL_ERROR
      "embedded_pidr: Memory region '${region_name}' is not an eligible "
      "executable low-latency RAM region (Flash/ROM/DTCM/Backup SRAM cannot "
      "be used for critical code relocation). Disable "
      "CONFIG_EMBEDDED_PIDR_RELOCATE or select an executable region (e.g. ITCM "
      "or executable CCM SRAM).")
  endif()

  # Reject data-only CCM on STM32 families where CCM is D-Bus only (e.g. F4/F2).
  if(_reg_upper MATCHES "^CCM" AND (CONFIG_SOC_SERIES_STM32F4X OR CONFIG_SOC_SERIES_STM32F2X))
    message(FATAL_ERROR
      "embedded_pidr: CCM memory on STM32F4/F2 series is data-only (D-Bus) and "
      "cannot execute instructions. Do not confuse STM32F4 data CCM with "
      "STM32G4 executable CCM SRAM.")
  endif()

  if(dt_node_path)
    # Check compatibles on the Devicetree node.
    dt_prop(_compats PATH "${dt_node_path}" PROPERTY "compatible")
    if("arm,dtcm" IN_LIST _compats)
      message(FATAL_ERROR
        "embedded_pidr: Devicetree node '${dt_node_path}' (region '${region_name}') "
        "is compatible with 'arm,dtcm' (data TCM) and is not eligible for code "
        "execution. Use ITCM for code and place application buffers in DTCM.")
    endif()

    if("st,stm32-ccm" IN_LIST _compats AND NOT (CONFIG_SOC_SERIES_STM32G4X OR CONFIG_SOC_SERIES_STM32F3X))
      message(FATAL_ERROR
        "embedded_pidr: Devicetree node '${dt_node_path}' uses 'st,stm32-ccm' on "
        "a SoC series where CCM is not verified as instruction-executable.")
    endif()

    # Check explicit linker region flags if specified in Devicetree.
    dt_prop(_region_flags PATH "${dt_node_path}" PROPERTY "zephyr,memory-region-flags")
    if(_region_flags AND NOT _region_flags MATCHES "x")
      message(FATAL_ERROR
        "embedded_pidr: Devicetree node '${dt_node_path}' (region '${region_name}') "
        "defines zephyr,memory-region-flags=\"${_region_flags}\" without execute "
        "permission ('x').")
    endif()

    # STM32G474 anti double-counting check (AN4296 / RM0440):
    # CCM SRAM (32 KiB at 0x10000000) is physically aliased at 0x20018000..0x2001FFFF
    # at the top of the default 128 KiB sram0 (0x20000000..0x2001FFFF).
    # If sram0 is not shrunk to <= 96 KiB, both regions alias the same physical SRAM!
    if(CONFIG_SOC_SERIES_STM32G4X)
      dt_reg_addr(_node_addr PATH "${dt_node_path}")
      if("${_node_addr}" STREQUAL "0x10000000")
        dt_has_chosen(_has_sram PROPERTY "zephyr,sram")
        if(_has_sram)
          dt_chosen(_sram_path PROPERTY "zephyr,sram")
          dt_reg_addr(_sram_addr PATH "${_sram_path}")
          dt_reg_size(_sram_size PATH "${_sram_path}")
          if("${_sram_addr}" STREQUAL "0x20000000" AND _sram_size GREATER 98304)
            message(FATAL_ERROR
              "embedded_pidr: STM32G4 physical memory aliasing detected! "
              "CCM SRAM at 0x10000000 (32 KiB) is physically aliased at "
              "0x20018000..0x2001FFFF inside sram0 (currently ${_sram_size} bytes "
              "at ${_sram_addr}). To avoid double-counting physical RAM and "
              "corrupting relocated code, shrink &sram0 to DT_SIZE_K(96) "
              "(0x20000000..0x20017FFF) in your Devicetree overlay (see ST AN4296).")
          endif()
        endif()
      endif()
    endif()

    # STM32H7 ITCM ECC initialization check:
    # Zephyr's soc/st/stm32/stm32h7x/soc_m7.c only initializes ITCM 64-bit ECC
    # on reset when chosen { zephyr,itcm = &itcm; } is present!
    if(CONFIG_SOC_SERIES_STM32H7X AND "arm,itcm" IN_LIST _compats)
      dt_has_chosen(_has_chosen_itcm PROPERTY "zephyr,itcm")
      if(NOT _has_chosen_itcm)
        message(FATAL_ERROR
          "embedded_pidr: STM32H7 ITCM selected ('${region_name}'), but "
          "chosen { zephyr,itcm = &itcm; } is not set in Devicetree. "
          "Zephyr's STM32H7 startup (soc_m7.c) requires zephyr,itcm in chosen "
          "to initialize 64-bit ITCM ECC before copying code into ITCM. "
          "Add 'chosen { zephyr,itcm = &itcm; };' to your board overlay.")
      endif()
    endif()
  endif()
endfunction()

# ---------------------------------------------------------------------------
# Selective code relocation via zephyr_code_relocate()
# ---------------------------------------------------------------------------
if(CONFIG_EMBEDDED_PIDR_RELOCATE)
  if(NOT CONFIG_CODE_DATA_RELOCATION)
    message(FATAL_ERROR
      "embedded_pidr: CONFIG_EMBEDDED_PIDR_RELOCATE=y requires "
      "CONFIG_CODE_DATA_RELOCATION=y.")
  endif()

  # Enumerate all status="okay" Devicetree nodes defining zephyr,memory-region.
  dt_comp_path(PIDR_DT_MEM_PATHS COMPATIBLE "zephyr,memory-region")

  set(PIDR_SELECTED_REGION "")
  set(PIDR_SELECTED_NODE "")

  if(CONFIG_EMBEDDED_PIDR_RELOCATE_AUTO)
    set(_auto_itcm_region "")
    set(_auto_itcm_node "")
    set(_auto_ccm_region "")
    set(_auto_ccm_node "")

    foreach(_path IN LISTS PIDR_DT_MEM_PATHS)
      dt_node_has_status(_is_okay PATH "${_path}" STATUS "okay")
      if(NOT _is_okay)
        continue()
      endif()

      dt_prop(_rname PATH "${_path}" PROPERTY "zephyr,memory-region")
      dt_prop(_compats PATH "${_path}" PROPERTY "compatible")
      dt_reg_addr(_raddr PATH "${_path}")

      # Priority 1: Executable ITCM (compatible = "arm,itcm")
      if("arm,itcm" IN_LIST _compats AND NOT _auto_itcm_region)
        set(_auto_itcm_region "${_rname}")
        set(_auto_itcm_node "${_path}")
      endif()

      # Priority 2: Executable CCM SRAM on verified families (STM32G4 / STM32F3)
      if((CONFIG_SOC_SERIES_STM32G4X OR CONFIG_SOC_SERIES_STM32F3X) AND NOT _auto_ccm_region)
        string(TOUPPER "${_rname}" _rname_upper)
        if("${_raddr}" STREQUAL "0x10000000" OR _rname_upper MATCHES "^CCM")
          set(_auto_ccm_region "${_rname}")
          set(_auto_ccm_node "${_path}")
        endif()
      endif()
    endforeach()

    if(_auto_itcm_region)
      set(PIDR_SELECTED_REGION "${_auto_itcm_region}")
      set(PIDR_SELECTED_NODE "${_auto_itcm_node}")
    elseif(_auto_ccm_region)
      set(PIDR_SELECTED_REGION "${_auto_ccm_region}")
      set(PIDR_SELECTED_NODE "${_auto_ccm_node}")
    else()
      message(FATAL_ERROR
        "embedded_pidr: Automatic relocation (CONFIG_EMBEDDED_PIDR_RELOCATE_AUTO) "
        "could not find any eligible executable ITCM or executable CCM SRAM "
        "region in Devicetree for board '${BOARD}'. "
        "Silent fallback to Flash or conventional SRAM is intentionally disabled. "
        "Either:\n"
        "  1. Add a Devicetree overlay defining an executable CCM/ITCM region "
        "(e.g. ccm0@10000000 with shrunk sram0 on STM32G474),\n"
        "  2. Select a region manually with CONFIG_EMBEDDED_PIDR_RELOCATE_MANUAL=y "
        "and CONFIG_EMBEDDED_PIDR_MEMORY_REGION=\"<REGION>\", or\n"
        "  3. Disable relocation (CONFIG_EMBEDDED_PIDR_RELOCATE=n).")
    endif()

  elseif(CONFIG_EMBEDDED_PIDR_RELOCATE_MANUAL)
    set(_manual_region "${CONFIG_EMBEDDED_PIDR_MEMORY_REGION}")
    string(STRIP "${_manual_region}" _manual_region)

    if("${_manual_region}" STREQUAL "")
      message(FATAL_ERROR
        "embedded_pidr: CONFIG_EMBEDDED_PIDR_RELOCATE_MANUAL=y requires "
        "CONFIG_EMBEDDED_PIDR_MEMORY_REGION to be set to a non-empty region name.")
    endif()

    set(_found_in_dt FALSE)
    foreach(_path IN LISTS PIDR_DT_MEM_PATHS)
      dt_node_has_status(_is_okay PATH "${_path}" STATUS "okay")
      if(NOT _is_okay)
        continue()
      endif()
      dt_prop(_rname PATH "${_path}" PROPERTY "zephyr,memory-region")
      if("${_rname}" STREQUAL "${_manual_region}")
        set(_found_in_dt TRUE)
        set(PIDR_SELECTED_REGION "${_rname}")
        set(PIDR_SELECTED_NODE "${_path}")
        break()
      endif()
    endforeach()

    if(NOT _found_in_dt)
      # Allow explicit linker-defined conventional RAM/SRAM only when manually chosen.
      if("${_manual_region}" STREQUAL "RAM" OR "${_manual_region}" STREQUAL "SRAM")
        set(PIDR_SELECTED_REGION "${_manual_region}")
        set(PIDR_SELECTED_NODE "")
      else()
        set(_available_regions "")
        foreach(_path IN LISTS PIDR_DT_MEM_PATHS)
          dt_node_has_status(_is_okay PATH "${_path}" STATUS "okay")
          if(_is_okay)
            dt_prop(_rname PATH "${_path}" PROPERTY "zephyr,memory-region")
            list(APPEND _available_regions "${_rname}")
          endif()
        endforeach()
        message(FATAL_ERROR
          "embedded_pidr: Manually requested memory region '${_manual_region}' "
          "was not found among active Devicetree zephyr,memory-region nodes "
          "for board '${BOARD}'. Available DT regions: [${_available_regions}] "
          "(plus linker 'RAM'). Silent fallback to Flash is disabled.")
      endif()
    endif()
  endif()

  # Validate executability and SoC-specific safety constraints (no silent fallback).
  _pidr_validate_exec_region("${PIDR_SELECTED_REGION}" "${PIDR_SELECTED_NODE}")

  if(CONFIG_EMBEDDED_PIDR_RELOCATE_RODATA)
    set(PIDR_RELOC_LOCATION "${PIDR_SELECTED_REGION}_TEXT_RODATA")
  else()
    set(PIDR_RELOC_LOCATION "${PIDR_SELECTED_REGION}_TEXT")
  endif()

  set(PIDR_NOKEEP_ARG "")
  if(CONFIG_EMBEDDED_PIDR_RELOCATE_NOKEEP)
    set(PIDR_NOKEEP_ARG NOKEEP)
  endif()

  message(STATUS
    "embedded_pidr: Relocating critical RT units to ${PIDR_RELOC_LOCATION}"
    " (NOKEEP=${CONFIG_EMBEDDED_PIDR_RELOCATE_NOKEEP},"
    " get_sample_id=${CONFIG_EMBEDDED_PIDR_RELOCATE_GET_SAMPLE_ID})")

  zephyr_code_relocate(
    FILES ${PIDR_CORE_RT_SOURCES}
    LOCATION ${PIDR_RELOC_LOCATION}
    ${PIDR_NOKEEP_ARG}
  )

  if(CONFIG_EMBEDDED_PIDR_RELOCATE_GET_SAMPLE_ID)
    if(DEFINED KERNEL_VERSION_MAJOR AND KERNEL_VERSION_MAJOR LESS 4)
      message(WARNING
        "embedded_pidr: CONFIG_EMBEDDED_PIDR_RELOCATE_GET_SAMPLE_ID requires "
        "zephyr_code_relocate(... FILTER ...), available in Zephyr >= 4.0 "
        "(detected ${KERNEL_VERSION_STRING}). Leaving pidr_get_sample_id() in "
        "Flash to avoid relocating cold lifecycle code into ${PIDR_SELECTED_REGION}.")
    else()
      zephyr_code_relocate(
        FILES "${PIDR_ROOT_DIR}/src/pidr_lifecycle.c"
        LOCATION ${PIDR_RELOC_LOCATION}
        FILTER ".*pidr_get_sample_id"
        ${PIDR_NOKEEP_ARG}
      )
    endif()
  endif()
endif()

endif() # CONFIG_EMBEDDED_PIDR
