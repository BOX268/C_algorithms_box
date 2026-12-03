#include "csb_array_view.h"
#include "csb_definitions.h"
#include "csb_statemachine.h"
#include <stdbool.h>
#undef NDEBUG
#include <assert.h>

#include <stdio.h>

#include "cab_datatypes.h"
#include "cab_dbscan.h"
#include "csb_array_view.h"
#include "csb_array_view_typed_wrapper.h"
#include "csb_array_view_types.h"
#include "csb_union_tree.h"
#include "hand_drawn_lidar.h"

void _print_all_points_cluster_tree(struct csb_array_view_uint *parents,
									struct csb_array_view_uint *ranks)
{

	cb_uint x = 0;
	cb_uint y = 0;
	cb_uint z = 0;
	cb_uint len = csb_array_view_uint_get_size(parents);
	while (1)
	{
		for (cb_uint i = 0; i < 20; i++)
		{
			printf("%03u ", x);
			x++;
			if (x >= len) break;
		}
		printf("\n");
		for (cb_uint i = 0; i < 20; i++)
		{
			const cb_uint *parent;
			parent = csb_array_view_uint_get_at(parents, y);
			printf("%03u ", *parent);
			y++;
			if (y >= len) break;
		}
		printf("\n");
		for (cb_uint i = 0; i < 20; i++)
		{
			const cb_uint *rank;
			rank = csb_array_view_uint_get_at(ranks, z);
			printf("%03u ", *rank);
			z++;
			if (z >= len) break;
		}
		printf("\n");
		printf("\n");

		if (y >= len) break;
	}
}

void _print_all_cluster_data(struct csb_array_view *cluster_data)
{
	for (cb_uint i = 0; i < csb_array_view_get_size(cluster_data); i++)
	{
		const struct cab_dbscan_cluster_data *data;
		data = (const struct cab_dbscan_cluster_data *)csb_array_view_get_at(
			cluster_data, i);
		printf("cluster %u, root %u, points count %u, mean pos %f %f, radius %f\n", i,
			   data->root_point, data->points_count, data->mean_position.x,
			   data->mean_position.y, data->radius);
	}
}

int main(int argc, char *argv[])
{
	printf("STARTING DBSCAN TESTS\n\n");

	// copy the points in a proper list
	struct csb_array_view_pointf2 points = csb_array_view_typed_init_with_data(
		hand_drawn_lidar_points, sizeof(struct pointf2),
		hand_drawn_lidar_points_count, hand_drawn_lidar_points_count);

	struct cab_dbscan_params params = {.core_min_neighbours = 3,
									   .reachability_rad = 20};

	enum cab_dbscan_point_label mem_plabels[hand_drawn_lidar_points_count] = {};
	struct csb_array_view_uint points_labels =
		csb_array_view_typed_init_with_data(
			mem_plabels, sizeof(enum cab_dbscan_point_label),
			hand_drawn_lidar_points_count, hand_drawn_lidar_points_count);

	struct cab_dbscan_cluster_data mem_cdata[40];
	struct csb_array_view cluster_data = csb_array_view_init(
		mem_cdata, sizeof(struct cab_dbscan_cluster_data), 40);

	struct cab_dbscan_cluster_data mem_index_buffer[40];
	struct csb_array_view_uint index_buffer = csb_array_view_typed_init(
		mem_index_buffer, sizeof(unsigned int), 40);

	cb_uint mem_union_parents[hand_drawn_lidar_points_count];
	cb_uint mem_union_rank[hand_drawn_lidar_points_count];
	struct csb_union_tree utree = csb_union_tree_init(
		mem_union_parents, mem_union_rank, hand_drawn_lidar_points_count);

	struct cab_dbscan_sm sm =
	{
		.core = csb_sm_core_init(),
		.params = params,
		._points = &points,
		._points_labels = &points_labels,
		._cluster_tree = &utree,
		._cluster_data = &cluster_data,
		._index_buffer = &index_buffer
	};

	assert(cab_dbscan_sm_data_validate(&sm) == CAB_ERR_NONE);

	printf("DBSCAN DATA INIT FINISHED\n\n");

	cab_dbscan_sm_begin(&sm);

	while (csb_sm_is_busy(&sm.core))
	{
		csb_sm_update(&sm.core);
		// printf(".");
	}
	printf("\n\n");


	printf("DBSCAN ANALYSIS FINISHED\n\n");

	_print_all_points_cluster_tree(&sm._cluster_tree->parents,
								   &sm._cluster_tree->rank);
	_print_all_cluster_data(sm._cluster_data);

	assert(sm.status == CAB_ERR_NONE);

	printf("DONE DBSCAN TESTS\n\n");

	return 0;
}
