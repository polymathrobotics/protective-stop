# SPDX-FileCopyrightText: 2026 Polymath Robotics
# SPDX-License-Identifier: Apache-2.0
#
# Host unit tests + structural coverage (statement/branch/MC-DC) for the pure
# E-stop decision core firmware/main/estop_verdict.c. The on-target Xtensa build
# cannot be gcov-instrumented (its JTAG pins are the E-stop loop pins GPIO39-42),
# so the SIL-critical decision logic is covered here on the host with GCC-14
# (-fcondition-coverage = MC/DC). See docs/safety/coverage_report.md.
#
#   make run        # build + run the tests
#   make coverage   # + line/branch/condition summary (needs gcc-14 + gcovr)

CC      ?= gcc-14
GCOV    ?= gcov-14
GCOVR   ?= gcovr
CFLAGS  ?= -O0 -g -Wall -Wextra --coverage -fcondition-coverage
INC     := -I../main -I../../pstop_c/pstop/include
SRCS    := ../main/estop_verdict.c test_estop_verdict.c

# Lifetime health counters: pure logic (edge detectors, blob codec, wear
# thresholds) split out of dcs_support for the same host-test reason.
HEALTH_INC  := -I../components/dcs_support/include
HEALTH_SRCS := ../components/dcs_support/src/dcs_health_logic.c test_dcs_health_logic.c

test_estop_verdict: $(SRCS)
	$(CC) $(CFLAGS) $(INC) -o $@ $(SRCS)

test_dcs_health_logic: $(HEALTH_SRCS)
	$(CC) $(CFLAGS) $(HEALTH_INC) -o $@ $(HEALTH_SRCS)

# dcs_nvs.c against a fake NVS (stub ESP headers in stubs/) with injectable write failures.
NVS_INC  := -Istubs -I../components/dcs_support/include -I../components/dcs_support/src -I../../common -I../../pstop_c/pstop/include
NVS_SRCS := ../components/dcs_support/src/dcs_nvs.c ../components/dcs_support/src/dcs_health_logic.c test_dcs_nvs_peers.c

test_dcs_nvs_peers: $(NVS_SRCS)
	$(CC) $(CFLAGS) $(NVS_INC) -o $@ $(NVS_SRCS)

# Comparator shared publish window (lockstep_window.h): pure header-only logic.
test_lockstep_window: test_lockstep_window.c ../main/lockstep_window.h
	$(CC) $(CFLAGS) -I../main -o $@ test_lockstep_window.c

.PHONY: run coverage clean
run: test_estop_verdict test_dcs_health_logic test_lockstep_window test_dcs_nvs_peers
	./test_estop_verdict
	./test_dcs_health_logic
	./test_lockstep_window
	./test_dcs_nvs_peers

coverage: run
	$(GCOVR) --root .. --gcov-executable $(GCOV) \
	  --filter '.*/estop_verdict\.c' \
	  --print-summary --txt --decisions \
	  --json-summary-pretty -o coverage-summary.json

clean:
	rm -f test_estop_verdict test_dcs_health_logic test_lockstep_window test_dcs_nvs_peers *.gcda *.gcno *.gcov coverage-summary.json
