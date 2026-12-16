# Sources listed explicitly (not globbed), so a stray file in src/ can't end
# up in the firmware by accident. cmd / diag / fc_decode / hold / msp_codec /
# telem_json are pure C and also built by the host tests (test/host).
idf_component_register(SRCS main.c
                            cmd.c
                            cmd_link.c
                            diag.c
                            msp.c
                            msp_codec.c
                            fc_decode.c
                            hold.c
                            load_test.c
                            telemetry.c
                            telem_json.c
                       INCLUDE_DIRS .
                       EMBED_TXTFILES ${CMAKE_SOURCE_DIR}/web/index.html)
