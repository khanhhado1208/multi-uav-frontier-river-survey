PY ?= python
export PYTHONPATH := src
export MPLBACKEND := Agg

.PHONY: help check test tables figures analysis check-run campaign

help:           ## show available verification and reproduction commands
	@awk 'BEGIN {FS = ":.*## "} /^[a-zA-Z_-]+:.*## / {printf "%-14s %s\n", $$1, $$2}' $(MAKEFILE_LIST)

check:          ## run the standard CPU checks in sequence
	$(MAKE) test
	$(MAKE) tables
	$(MAKE) analysis
	$(MAKE) check-run

test:            ## unit, regression and evidence-reproduction tests
	$(PY) -m pytest

tables:          ## rebuild docs/paper/tables from committed evidence; git diff must stay empty
	$(PY) tools/paper/build_tables.py
	git diff --exit-code -- docs/paper

figures:         ## rebuild docs/paper/figures (PDF and PNG)
	$(PY) tools/paper/build_figures.py

analysis:        ## rebuild the re-run analysis from the committed run summaries and compare with the committed files
	$(PY) -m pytest -q tests/test_rerun_w1g_analysis.py

check-run:       ## fly one recorded mission again; same decisions, floats equal up to rounding
	PYTHON=$(PY) ./scripts/check_one_run.sh

campaign:        ## all 1,064 missions of the frozen configuration (about 4.3 CPU-hours)
	PYTHON=$(PY) ./scripts/run_frozen_campaign.sh
