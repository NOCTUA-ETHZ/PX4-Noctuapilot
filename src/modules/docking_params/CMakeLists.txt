px4_add_module(
	MODULE modules__docking_params
	MAIN docking_params
	SRCS DockingParams.cpp
	MODULE_CONFIG module.yaml
	DEPENDS px4_work_queue
)
