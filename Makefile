# Host unit tests, OpenUV syntax check, and .app.txt bundle builder.
CC ?= gcc
CFLAGS ?= -std=c11 -Wall -Wextra -Werror -Ipocsag
FW ?= /workspace/openuv-fw-static-addr/src

.PHONY: all test syntax bundle clean

all: test syntax bundle

test: tests/host_test
	./tests/host_test

tests/host_test: tests/host_test.c pocsag/pocsag.c pocsag/store.c pocsag/pocsag.h pocsag/store.h
	$(CC) $(CFLAGS) -o $@ tests/host_test.c pocsag/pocsag.c pocsag/store.c

syntax:
	$(CC) -std=c11 -Wall -Wextra -Werror -fsyntax-only -I$(FW) -Ipocsag pocsag/pocsag_app.c
	$(CC) -std=c11 -Wall -Wextra -Werror -fsyntax-only -I$(FW) -Ipocsag pocsag/pocsag.c
	$(CC) -std=c11 -Wall -Wextra -Werror -fsyntax-only -I$(FW) -Ipocsag pocsag/store.c

bundle:
	python3 tools/make_bundle.py POCSAG.app.txt

clean:
	rm -f tests/host_test
