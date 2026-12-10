define acs_status
    monitor halt

    printf "\n=== ACS PERFORMANCE ===\n"
    p acs_exec_count
    p acs_exec_time_ms
    p acs_max_exec_time_ms
    p acs_overrun_count

    printf "\n=== FLIGHT STATE ===\n"
    p current_flight_state

    printf "\n=== LOGGER STATUS ===\n"
    p logger_status
    p started
    p finishing
    p block_sequence
    p records_written
    p acs_records_written
    p dropped_records
    p acs_dropped_records

    printf "\n=== FLASH STATUS ===\n"
    p flash.op
    p flash.state
    p flash.result
    p flash.busy
    p/x flash.address
    p flash.remaining
    p flash.chunk_len
    p flash.deadline_ms
    p flash.spi_pending

    printf "\n=== SPI STATUS ===\n"
    p spi1.busy
    p spi1.error
    p spi1.result
    p spi1.tx_dma_done
    p spi1.rx_dma_done

    printf "\n=== END STATUS ===\n"
end
