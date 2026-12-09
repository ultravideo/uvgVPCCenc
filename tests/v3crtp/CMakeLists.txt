# RTP output (ENABLE_V3CRTP): the encoding must succeed, there is no MD5 check. The RTP layer does not depend on the encoder settings,
# so the tests vary the ports and the SDP output.

# uvg_add_v3crtp_test(<name> <sequence> <frame count> <uvgvpcc parameters> <ports> <sdp directory or "-">)
function(uvg_add_v3crtp_test name seq frames params ports sdp_dir)
    uvg_ci_input_path(input ${seq})
    set(sdp_option "")
    if(NOT sdp_dir STREQUAL "-")
        set(sdp_option "--sdp-outdir=${sdp_dir}")
    endif()
    add_test(NAME v3crtp_${name}_encoding
        COMMAND uvgVPCCenc -i ${input} -n ${frames} -t 4 --dst-address=127.0.0.1 --dst-port=${ports} ${sdp_option}
                --uvgvpcc "${params},logLevel=DEBUG")
    # The tests share the RTP ports and the SDP directory: one at a time, even when ctest runs tests in parallel.
    set_tests_properties(v3crtp_${name}_encoding PROPERTIES TIMEOUT 300 RESOURCE_LOCK v3crtp_ports)
endfunction()

uvg_add_v3crtp_test(AI_1port ReadyForWinter 4 "presetName=veryfast,mode=AI,rate=32-42-4" "8890" "-")
uvg_add_v3crtp_test(RA_1port ReadyForWinter 4 "presetName=veryfast,mode=RA,rate=32-42-4" "8890" "-")
uvg_add_v3crtp_test(RA_1port_sdp ReadyForWinter 4 "presetName=veryfast,mode=RA,rate=32-42-4" "8890" ${UVG_CI_BITSTREAM_DIR})
uvg_add_v3crtp_test(AI_4ports_sdp FlowerWave 2 "presetName=fast,mode=AI,rate=32-42-4,doubleLayer=false" "8890,8891,8892,8893" ${UVG_CI_BITSTREAM_DIR})
uvg_add_v3crtp_test(RA_5ports ReadyForWinter 4 "presetName=slow,mode=RA,rate=16-22-2" "8890,8891,8892,8893,8894" "-")
