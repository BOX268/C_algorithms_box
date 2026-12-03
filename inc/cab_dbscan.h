#ifndef __DBSCAN_H
#define __DBSCAN_H

#include <stddef.h>
#include <stdint.h>

#include "cglm/vec2.h"

#include "cab_datatypes.h"
#include "csb_array_view_types.h"
#include "csb_statemachine.h"
#include "csb_union_tree.h"

struct cab_dbscan_params
{
	/// Max distance for two points to be directly reachable.
	float reachability_rad;
	/// Minimum number of directly reachable points for one to be a core point.
	cb_uint core_min_neighbours;
};

/// structure containing output cluster data
struct cab_dbscan_cluster_data
{
	/**
	 * Which point is the root in the cluster in the
	 * output union tree.
	 */
	cb_uint root_point;

	/// How many total points in this cluster
	cb_uint points_count;

	/// Mean position from all the contained points
	struct pointf2 mean_position;

	/// The min radius of a circle containing all the cluster's points,
	/// with mean_position as its center.
	float radius;
};

/// DBSCAN labels for points
enum cab_dbscan_point_label : cb_uint
{
	CAB_DBSCAN_POINT_LABEL_NOISE = 0,
	CAB_DBSCAN_POINT_LABEL_BORDER,
	CAB_DBSCAN_POINT_LABEL_CORE,
};

struct cab_dbscan_sm
{
	struct csb_sm_core core;

	cb_uint _c1; // counting variable, usage depend on current state
	cb_uint _c2; // counting variable, usage depend on current state
	enum cab_err status;

	/// Various parameters for the DBSCAN algorithm
	struct cab_dbscan_params params;
	/// The 2D data points to run the algorithm on
	const struct csb_array_view_pointf2 *_points;
	/// Union tree structure used for clustering.
	struct csb_union_tree *_cluster_tree;
	/// Array view storing points labels
	struct csb_array_view_uint *_points_labels;
	/// Array view to a buffer used for various temp purposes during the
	/// algorithm run.
	struct csb_array_view_uint *_index_buffer;
	/// An array of struct cab_dbscan_cluster_data to store the clustering
	/// results.
	struct csb_array_view *_cluster_data;
};

enum cab_err cab_dbscan_sm_init(struct cab_dbscan_sm *sm,
							const struct cab_dbscan_params params,
								const struct csb_array_view_pointf2 *points,
								struct csb_union_tree *cluster_tree,
								struct csb_array_view_uint *points_labels,
								struct csb_array_view_uint *neighbours_buffer);

/**
 * Verify if the statemachine data input and output fields are
 * correctly initialized.
 */
enum cab_err cab_dbscan_sm_data_validate(struct cab_dbscan_sm *sm);

/**delete history behind a commit
 * Runs the DBSCAN algorithm, if the data is valid.
 */
enum cab_err cab_dbscan_sm_begin(struct cab_dbscan_sm *sm);

#endif
