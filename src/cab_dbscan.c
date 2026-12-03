#include "cab_dbscan.h"

#include <stdio.h>
#include <stdlib.h>

#include "cab_datatypes.h"
#include "cglm/types.h"
#include "cglm/vec2.h"
#include "csb_array_view.h"
#include "csb_array_view_types.h"
#include "csb_definitions.h"
#include "csb_statemachine.h"
#include "csb_union_tree.h"

#define __return_fatal_error(err)                                              \
	sm->status = err;                                                          \
	csb_sm_stop(core);                                                         \
	_dbscan_error_callback();                                                  \
	return;

void _dbscan_error_callback() {}

const struct csb_sm_state cab_dbscan_sm_state_clusterdata;
const struct csb_sm_state cab_dbscan_sm_state_clusterdata_2;

void _cab_dbscan_sm_state_clustering_wake(struct csb_sm_core *core)
{
	struct cab_dbscan_sm *sm = (struct cab_dbscan_sm *)core;

	if (csb_array_view_pointf2_get_size(sm->_points) < 2) { csb_sm_stop(core); }

	sm->_c1 = 0;
	sm->_c2 = 1;
	csb_array_view_uint_set_size(sm->_index_buffer, 0);
	csb_union_tree_clear(sm->_cluster_tree);

	// clear points labelling
	cb_uint len = csb_array_view_uint_get_size(sm->_points_labels);
	for (cb_uint i = 0; i < len; i++)
	{
		cb_uint *val;
		val = csb_array_view_uint_get_at_mut(sm->_points_labels, i);
		if (val != NULL) *val = CAB_DBSCAN_POINT_LABEL_NOISE;
	}
}

int _process_point(struct cab_dbscan_sm *sm, cb_uint current_point_index)
{
	if (csb_array_view_uint_get_size(sm->_index_buffer) >=
		sm->params.core_min_neighbours)
	{
		// this point is a core point,
		// it adds it neighbours to its cluster
		cb_uint *label;
		label = csb_array_view_uint_get_at_mut(sm->_points_labels,
											   current_point_index);
		if (label == NULL) return 1;
		*label = CAB_DBSCAN_POINT_LABEL_CORE;

		for (cb_uint i = 0; i < csb_array_view_uint_get_size(sm->_index_buffer);
			 i++)
		{
			const cb_uint *neighbour_index;
			neighbour_index = csb_array_view_uint_get_at(sm->_index_buffer, i);
			if (neighbour_index == NULL) return 1;

			cb_uint *label;
			label = csb_array_view_uint_get_at_mut(sm->_points_labels,
												   *neighbour_index);

			if (*label == CAB_DBSCAN_POINT_LABEL_NOISE)
			{
				*label = CAB_DBSCAN_POINT_LABEL_BORDER;
			}

			csb_union_tree_unite(sm->_cluster_tree, current_point_index,
								 *neighbour_index);
		}
	}
	return 0;
}

void _cab_dbscan_sm_state_clustering_run(struct csb_sm_core *core)
{
	struct cab_dbscan_sm *sm = (struct cab_dbscan_sm *)core;

	cb_uint p1_index = sm->_c1;
	cb_uint p2_index = sm->_c2;

	// fetch points coords
	vec2 *p1 = (vec2 *)csb_array_view_pointf2_get_at(sm->_points, p1_index);
	if (p1 == NULL) { return; }
	vec2 *p2 = (vec2 *)csb_array_view_pointf2_get_at(sm->_points, p2_index);
	if (p2 == NULL) { return; }

	// check if the points are within distance
	float d = glm_vec2_distance(*p1, *p2);

	if (d < sm->params.reachability_rad)
	{
		enum csb_err err =
			csb_array_view_uint_append_tail(sm->_index_buffer, &p2_index);
		if (err != CSB_ERR_NONE) { return; }
	}

	// looping the points
	sm->_c2++;

	// make sure not to compare a point to itself in the next iteration
	// (this way of doing it works for all c1 but c1==0,
	// but this case is taken care of in the initialisation.
	if (sm->_c2 == sm->_c1) sm->_c2++;

	if (sm->_c2 >= csb_array_view_pointf2_get_size(sm->_points))
	{
		if (_process_point(sm, p1_index) != 0)
		{
			__return_fatal_error(CAB_ERR_DATA_STRUCTURE)
		}
		sm->_c1++;
		sm->_c2 = 0;
		csb_array_view_uint_set_size(sm->_index_buffer, 0);
	}

	if (sm->_c1 >= csb_array_view_pointf2_get_size(sm->_points) - 1)
	{
		csb_sm_switch(core, &cab_dbscan_sm_state_clusterdata);
	}
}

const struct csb_sm_state cab_dbscan_sm_state_clustering = {
	.wake = _cab_dbscan_sm_state_clustering_wake,
	.run = _cab_dbscan_sm_state_clustering_run,
	.stop = NULL,
};

void _cab_dbscan_sm_state_clusterdata_wake(struct csb_sm_core *core)
{
	struct cab_dbscan_sm *sm = (struct cab_dbscan_sm *)core;

	if (csb_union_tree_get_size(sm->_cluster_tree) == 0) { csb_sm_stop(core); }

	sm->_c1 = 0;
	sm->_c2 = 1;
	csb_array_view_uint_set_size(sm->_index_buffer, 0);
	csb_array_view_set_size(sm->_cluster_data, 0);
}

// knowing the root of this node from the clustering union tree,
// give the corresponding cluster id.
cb_uint _get_cluster_id_from_root(struct cab_dbscan_sm *sm,
								  cb_uint cluster_root)
{
	for (cb_uint i = 0; i < csb_array_view_get_size(sm->_cluster_data);
		 i++)
	{
		const struct cab_dbscan_cluster_data *val;
		val = csb_array_view_get_at(sm->_cluster_data, i);
		printf("want %u, got %u\n", cluster_root, val->root_point);
		if (val->root_point == cluster_root) return i + 1;
	}
	return 0;
}

int _cluster_exist(struct cab_dbscan_sm *sm, cb_uint cluster_root)
{ return _get_cluster_id_from_root(sm, cluster_root) != 0; }

void _cab_dbscan_sm_state_clusterdata_run(struct csb_sm_core *core)
{
	struct cab_dbscan_sm *sm = (struct cab_dbscan_sm *)core;

	// what is called in the rest of this body "cluster ID" is
	// the index of this cluster's data, PLUS 1.
	// the indices are unsigned and 0 is used as a return value for not found
	// clusters.

	// in this stats, c1 keep track of the point index to examine at each run
	cb_uint p_index = sm->_c1;

	const enum cab_dbscan_point_label *label;
	label = csb_array_view_uint_get_at(sm->_points_labels, p_index);
	const struct pointf2 *point;
	point = csb_array_view_pointf2_get_at(sm->_points, p_index);

	if (*label == CAB_DBSCAN_POINT_LABEL_BORDER) printf("BORDER\n");
	if (*label != CAB_DBSCAN_POINT_LABEL_NOISE)
	{

		cb_uint cluster_root;
		enum csb_err err = csb_union_tree_get_set_of(sm->_cluster_tree, p_index,
													 &cluster_root);
		if (err != CSB_ERR_NONE)
		{
			__return_fatal_error(CAB_ERR_DATA_STRUCTURE)
		}

		// fetch the cluster ID of this point
		cb_uint c_data_id = _get_cluster_id_from_root(sm, cluster_root);

		// if no cluster ID and data exists for the point yet,
		// create it
		if (c_data_id == 0)
		{
			// csb_array_view_uint_append_tail(sm->_index_buffer,
			// &cluster_root);

			struct cab_dbscan_cluster_data data = {
				.root_point = cluster_root,
				.points_count = 0,
				.mean_position = (struct pointf2){.x = 0, .y = 0}};

			err = csb_array_view_append_tail(sm->_cluster_data, &data);
			if (err != CSB_ERR_NONE)
			{
				__return_fatal_error(CAB_ERR_DATA_STRUCTURE)
			}

			// the cluster ID is index+1, so we directly get the size
			c_data_id = csb_array_view_get_size(sm->_cluster_data);
		}

		struct cab_dbscan_cluster_data *c_data;
		c_data = csb_array_view_get_at_mut(sm->_cluster_data, c_data_id - 1);
		if (err != CSB_ERR_NONE)
		{
			__return_fatal_error(CAB_ERR_DATA_STRUCTURE)
		}

		c_data->mean_position.x += point->x;
		c_data->mean_position.y += point->y;
		c_data->points_count++;
	}

	sm->_c1++;
	if (sm->_c1 >= csb_array_view_pointf2_get_size(sm->_points))
	{
		csb_sm_switch(core, &cab_dbscan_sm_state_clusterdata_2);
	}
}

void _cab_dbscan_sm_state_clusterdata_stop(struct csb_sm_core *core)
{
	struct cab_dbscan_sm *sm = (struct cab_dbscan_sm *)core;

	// finalise the mean position calculation with a division
	for (cb_uint i = 0; i < csb_array_view_get_size(sm->_cluster_data); i++)
	{
		struct cab_dbscan_cluster_data *val;
		val = csb_array_view_get_at_mut(sm->_cluster_data, i);
		val->mean_position.x = val->mean_position.x / val->points_count;
		val->mean_position.y = val->mean_position.y / val->points_count;
	}
}

const struct csb_sm_state cab_dbscan_sm_state_clusterdata = {
	.wake = _cab_dbscan_sm_state_clusterdata_wake,
	.run = _cab_dbscan_sm_state_clusterdata_run,
	.stop = _cab_dbscan_sm_state_clusterdata_stop,
};

void _cab_dbscan_sm_state_clusterdata_2_wake(struct csb_sm_core *core)
{
	struct cab_dbscan_sm *sm = (struct cab_dbscan_sm *)core;

	sm->_c1 = 0;
	sm->_c2 = 1;
}

void _cab_dbscan_sm_state_clusterdata_2_run(struct csb_sm_core *core)
{
	struct cab_dbscan_sm *sm = (struct cab_dbscan_sm *)core;

	// measure the radius of each cluster

	// in this stats, c1 keep track of the point index to examine at each run
	cb_uint p_index = sm->_c1;

	const enum cab_dbscan_point_label *label;
	label = csb_array_view_uint_get_at(sm->_points_labels, p_index);
	const struct pointf2 *point;
	point = csb_array_view_pointf2_get_at(sm->_points, p_index);

	if (*label != CAB_DBSCAN_POINT_LABEL_NOISE)
	{

		cb_uint cluster_root;
		enum csb_err err = csb_union_tree_get_set_of(sm->_cluster_tree, p_index,
													 &cluster_root);
		if (err != CSB_ERR_NONE)
		{
			__return_fatal_error(CAB_ERR_DATA_STRUCTURE)
		}

		// fetch the cluster ID of this point
		cb_uint c_data_id = _get_cluster_id_from_root(sm, cluster_root);

		struct cab_dbscan_cluster_data *c_data;
		c_data = csb_array_view_get_at_mut(sm->_cluster_data, c_data_id - 1);

		float distance = sqrtf(powf(c_data->mean_position.x - point->x, 2) +
							   powf(c_data->mean_position.y - point->y, 2));

		if (distance > c_data->radius) { c_data->radius = distance; }
	}

	sm->_c1++;
	if (sm->_c1 >= csb_array_view_pointf2_get_size(sm->_points))
	{
		csb_sm_stop(core);
	}
}

void _cab_dbscan_sm_state_clusterdata_2_stop(struct csb_sm_core *core) {}

const struct csb_sm_state cab_dbscan_sm_state_clusterdata_2 = {
	.wake = _cab_dbscan_sm_state_clusterdata_2_wake,
	.run = _cab_dbscan_sm_state_clusterdata_2_run,
	.stop = _cab_dbscan_sm_state_clusterdata_2_stop,
};

enum cab_err cab_dbscan_sm_init(struct cab_dbscan_sm *sm,
								const struct cab_dbscan_params params,
								const struct csb_array_view_pointf2 *points,
								struct csb_union_tree *cluster_tree,
								struct csb_array_view_uint *points_labels,
								struct csb_array_view_uint *neighbours_buffer)
{
	// validity check
	if (sm == NULL) return CAB_ERR_BAD_INPUT;
	if (!csb_array_view_pointf2_is_valid(points)) return CAB_ERR_BAD_INPUT;
	if (!csb_union_tree_is_valid(cluster_tree)) return CAB_ERR_BAD_INPUT;
	if (csb_union_tree_get_size(cluster_tree) !=
		csb_array_view_pointf2_get_size(points))
		return CAB_ERR_BAD_INPUT;

	*sm = (struct cab_dbscan_sm){.core = csb_sm_core_init(),
								 .params = params,
								 ._points = points,
								 ._cluster_tree = cluster_tree,
								 ._points_labels = points_labels,
								 ._index_buffer = neighbours_buffer,
								 ._c1 = 0,
								 ._c2 = 0};
	return CAB_ERR_NONE;
}

enum cab_err cab_dbscan_sm_data_validate(struct cab_dbscan_sm *sm)
{
	if (sm == NULL) return CAB_ERR_NULL_INPUT;

	if (sm->_points == NULL) return CAB_ERR_NULL_INPUT;
	if (sm->_points_labels == NULL) return CAB_ERR_NULL_INPUT;
	if (sm->_cluster_data == NULL) return CAB_ERR_NULL_INPUT;
	if (sm->_cluster_tree == NULL) return CAB_ERR_NULL_INPUT;
	if (sm->_index_buffer == NULL) return CAB_ERR_NULL_INPUT;

	if (!csb_array_view_pointf2_is_valid(sm->_points)) return CAB_ERR_BAD_INPUT;
	if (!csb_array_view_uint_is_valid(sm->_points_labels))
		return CAB_ERR_BAD_INPUT;
	if (!csb_array_view_is_valid(sm->_cluster_data)) return CAB_ERR_BAD_INPUT;
	if (!csb_union_tree_is_valid(sm->_cluster_tree)) return CAB_ERR_BAD_INPUT;
	if (!csb_array_view_uint_is_valid(sm->_index_buffer))
		return CAB_ERR_BAD_INPUT;

	if (csb_union_tree_get_size(sm->_cluster_tree) !=
		csb_array_view_pointf2_get_size(sm->_points))
		return CAB_ERR_BAD_INPUT;

	return CAB_ERR_NONE;
}

enum cab_err cab_dbscan_sm_begin(struct cab_dbscan_sm *sm)
{
	sm->status = CAB_ERR_NONE;
	return csb_sm_switch(&sm->core, &cab_dbscan_sm_state_clustering) ==
				   CSB_ERR_NONE
			   ? CAB_ERR_NONE
			   : CAB_ERR_DATA_STRUCTURE;
}
