# GT Lab v5 — Makefile
#
# Builds the gt_lab_v5 ROS package only.
# tb3_marvelmind_ekf_custom must be built separately
# (it's a sibling package — owns its own build).

PKG := gt_lab_v5
WS  := ~/ros2_ws

.PHONY: build test clean install_symlink help

help:
	@echo "GT Lab v5 — Makefile targets:"
	@echo "  make build           — colcon build $(PKG)"
	@echo "  make test            — run unit tests"
	@echo "  make clean           — remove build/install/log"
	@echo "  make install_symlink — symlink package into ROS workspace"
	@echo ""
	@echo "NOTE: This Makefile builds gt_lab_v5 only."
	@echo "tb3_marvelmind_ekf_custom must be built separately."
	@echo "If both are in the same workspace, you can also run:"
	@echo "  cd $(WS) && colcon build --packages-select $(PKG) tb3_marvelmind_ekf_custom"

install_symlink:
	mkdir -p $(WS)/src
	ln -sf $(CURDIR)/$(PKG) $(WS)/src/$(PKG)
	@echo "Symlinked $(PKG) into $(WS)/src/"
	@echo "Don't forget: tb3_marvelmind_ekf_custom must also be in $(WS)/src/"

build:
	cd $(WS) && colcon build --packages-select $(PKG) --symlink-install
	@echo ""
	@echo "Build complete. Source the workspace:"
	@echo "  source $(WS)/install/setup.bash"

test:
	cd tests && bash run_all_tests.sh

clean:
	rm -rf $(WS)/build $(WS)/install $(WS)/log
