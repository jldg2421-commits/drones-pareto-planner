PYTHON ?= python3
.PHONY: run test

run:
	$(PYTHON) main.py

test:
	$(PYTHON) -m tests.verify_suite
