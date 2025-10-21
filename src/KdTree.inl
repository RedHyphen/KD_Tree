/**************************************************************************
* @file
* KdTree.inl
* @author
* Low Yue Jun, yuejun.low, yuejun.low@digipen.edu
* @date
* 2025/07/13 (YYYY/MM/DD)
* @brief
* Inline implementations of KD-tree functions declared in KdTree.hpp.
* Contains:
* - KdTreeNode accessors
* - Recursive buildNode, traverse_find_closest, and helper routines for KdTree<T>
* @copyright
* Copyright (C) 2025 DigiPen Institute of Technology.
***************************************************************************/


namespace CS350
{
	/**************************************************************************
	* @brief
	* Retrieves the index of the right (second) child of this internal KD-tree node.
	* The index of the right child node within the KD-tree's node array.
	**************************************************************************/
	int KdTreeNode::next_child() const
	{
		return m_subnode_index >> 2;
	}

	/**************************************************************************
	* @brief
	* Retrieves the index of the first primitive stored in this leaf node.
	* @return
	* Index into the global primitive array where this leaf's primitives begin.
	***************************************************************************/
	int KdTreeNode::primitive_start() const
	{
		return m_start_primitive;
	}

	/**************************************************************************
	* @brief
	* Retrieves the number of primitives in this leaf node
	* @return
	* Number of primitives contained in this leaf
	**************************************************************************/
	int KdTreeNode::primitive_count() const
	{
		return m_count >> 2;
	}

	/**************************************************************************
	* @brief
	* Retrieves the splitting axis of this internal node
	* @return
	* 0 = X-axis, 1 = Y-axis, 2 = Z-axis
	**************************************************************************/
	int KdTreeNode::axis() const
	{
		return m_subnode_index & 0x3u;
	}

	/**************************************************************************
	* @brief
	* Checks whether this node is a leaf (no children)
	* @return
	* True if this node is a leaf, false otherwise
	**************************************************************************/
	bool KdTreeNode::is_internal() const
	{
		return !is_leaf();
	}

	/**************************************************************************
	* @brief
	* Checks whether this node is internal (has children)
	* @return
	* True if this node is internal, false otherwise
	**************************************************************************/
	bool KdTreeNode::is_leaf() const
	{
		return (m_count & 0x3u) == 0x3u;
	}

	/**************************************************************************
	* @brief
	* Retrieves the splitting plane position along the split axis
	* @return
	* The coordinate of the dividing plane
	**************************************************************************/
	float KdTreeNode::split() const
	{
		return m_split;
	}

	/**************************************************************************
	* @brief
	* Builds a subtree of the KD-tree from a list of primitives at the given depth
	* @param prims
	* Primitives to include in this node/subtree
	* @param depth
	* Current depth in the KD-tree used to choose split axis
	***************************************************************************/
	template<typename T>
	void KdTree<T>::buildNode(std::vector<T> const &prims, int depth)
	{
		size_t const nodeIdx{ m_nodes.size() };
		m_nodes.emplace_back();
		Aabb nodeBox{ &prims[0][0], 3 };
		for (size_t i{ 1 }; i < prims.size(); ++i)
		{
			Aabb triBox{ &prims[i][0], 3 };
			nodeBox = Aabb{ nodeBox,triBox };
		}
		m_aabbs.push_back(nodeBox);

		float const leafCost{ m_cfg.cost_intersection * static_cast<float>(prims.size()) };

		if (m_cfg.cost_traversal >= leafCost || depth >= m_cfg.max_depth || static_cast<int>(prims.size()) <= m_cfg.min_triangles)
		{
			m_nodes[nodeIdx].m_start_primitive = static_cast<unsigned>(m_triangles.size());
			m_nodes[nodeIdx].m_count = (static_cast<unsigned>(prims.size()) << 2) | 0x3u;
			m_triangles.insert(m_triangles.end(), prims.begin(), prims.end());
			return;
		}

		int const dim{ depth % 3 };
		std::vector<T> sorted{ prims };
		size_t const half{ sorted.size() / 2 };
		auto midIt{ sorted.begin() + half };

		std::nth_element(sorted.begin(), midIt, sorted.end(), [dim](T const &a, T const &b)
			{
				float const ca{ (a[0][dim] + a[1][dim] + a[2][dim]) / 3.f };
				float const cb{ (b[0][dim] + b[1][dim] + b[2][dim]) / 3.f };
				return ca < cb;
			});

		// Using centroid to get my "points" in a 3D region
		// Tried to split against axis but never got the right split
		auto const &leftPt{ sorted[half - 1] };
		auto const &rightPt{ sorted[half] };
		float const leftCentroid{ (leftPt[0][dim] + leftPt[1][dim] + leftPt[2][dim]) / 3.f };
		float const rightCentroid{ (rightPt[0][dim] + rightPt[1][dim] + rightPt[2][dim]) / 3.f };
		m_nodes[nodeIdx].m_split = 0.5f * (leftCentroid + rightCentroid);

		buildNode({ sorted.begin(),midIt }, depth + 1);
		size_t const rightChild{ m_nodes.size() };
		buildNode({ midIt,sorted.end() }, depth + 1);

		m_nodes[nodeIdx].m_subnode_index = (static_cast<unsigned>(rightChild) << 2) | (static_cast<unsigned>(dim) & 0x3u);
	}

	/**************************************************************************
	* @brief
	* Builds the KD-tree from a list of input primitives
	* @param all_triangles
	* Primitives to build the tree with
	**************************************************************************/
	template<typename T>
	void KdTree<T>::build(std::vector<T> const &all_triangles)
	{
		m_nodes.clear();
		m_aabbs.clear();
		m_triangles.clear();
		if (all_triangles.empty())
		{
			return;
		}
		buildNode(all_triangles, 0);
	}


	/**************************************************************************
	* @brief
	* Traverses the KD-tree recursively to find the closest primitive intersecting ray r
	* @param r
	* Ray to trace against the tree
	* @param idx
	* Index of the current node in m_nodes
	* @param out_t
	* On input, the maximum distance to consider; on output, updated to the closest hit distance found
	* @param best
	* On output, pointer to the primitive corresponding to the hit at distance out_t
	**************************************************************************/
	template<typename T>
	void KdTree<T>::traverse_find_closest(Ray const &r, int idx, float &out_t, T const *&best) const
	{
		if (idx >= static_cast<int>(m_nodes.size()))
		{
			return;
		}
		auto const &node{ m_nodes[idx] };
		auto const isect{ r.intersect(m_aabbs[idx]) };
		if (!isect || isect.t >= out_t)
		{
			return;
		}
		auto &stats{ Stats::instance() };
		stats.kdtree_last_traversed_nodes.push_back(idx);
		if (node.is_leaf())
		{
			int const start{ node.primitive_start() };
			int const cnt{ node.primitive_count() };
			for (int i{}; i < cnt; ++i)
			{
				auto const triI{ r.intersect(m_triangles[start + i]) };
				if (triI && triI.t > 0.f && triI.t < out_t)
				{
					out_t = triI.t;
					best = &m_triangles[start + i];
				}
			}
		}
		else
		{
			int const axis{ node.axis() };
			float const split{ node.split() };
			int const left{ idx + 1 };
			int const right{ node.next_child() };
			float const ro{ r.start[axis] };
			int const near{ ro <= split ? left : right };
			int const far{ ro <= split ? right : left };
			traverse_find_closest(r, near, out_t, best);
			float const rd{ r.dir[axis] };
			if (std::abs(rd) > 1e-6f)
			{
				float const tplane{ (split - ro) / rd };
				if (tplane < out_t)
				{
					traverse_find_closest(r, far, out_t, best);
				}
			}
		}
	}

	/**************************************************************************
	* @brief
	* Finds the closest primitive intersected by ray r in the KD-tree
	* @param r
	* Ray to trace against the tree
	* @param out_t
	* On input: maximum distance to consider; on output: updated to the closest hit distance found or -1 if none
	* @return
	* Pointer to the closest primitive, or nullptr if no intersection
	**************************************************************************/
	template<typename T>
	T const *KdTree<T>::get_closest(Ray const &r, float &out_t) const
	{
		out_t = std::numeric_limits<float>::infinity();
		auto &stats{ Stats::instance() };
		stats.query_count++;
		stats.kdtree_last_traversed_nodes.clear();
		T const *best{};
		if (!m_nodes.empty())
		{
			traverse_find_closest(r, 0, out_t, best);
		}
		if (!best)
		{
			out_t = -1.f;
		}
		return best;
	}

	/**************************************************************************
	* @brief
	* Gathers all primitives from the subtree rooted at the specified node into a vector
	* @param node_index
	* Index of the node in the KD-tree whose primitives to gather
	* @param out_triangles
	* Vector to populate with the retrieved primitives
	**************************************************************************/
	template<typename T>
	void KdTree<T>::get_triangles(size_t node_index, std::vector<T> &out_triangles) const
	{
		KdTreeNode const &node{ m_nodes[node_index] };
		out_triangles.clear();
		if (node.is_leaf())
		{
			int const start{ node.primitive_start() };
			int const count{ node.primitive_count() };
			out_triangles.reserve(count);
			for (int i{}; i < count; ++i)
			{
				out_triangles.push_back(m_triangles[start + i]);
			}
		}
		else
		{
			int const left{ static_cast<int>(node_index + 1) };
			int const right{ node.next_child() };
			std::vector<T> lt{};
			std::vector<T> rt{};
			get_triangles(left, lt);
			get_triangles(right, rt);
			out_triangles.reserve(lt.size() + rt.size());
			out_triangles.insert(out_triangles.end(), lt.begin(), lt.end());
			out_triangles.insert(out_triangles.end(), rt.begin(), rt.end());
		}
	}

	/**************************************************************************
	* @brief
	* Computes the depth of the subtree rooted at the specified node recursively
	* @param node_index
	* Index of the node in the KD-tree whose subtree depth to compute
	* @return
	* 1 for leaf nodes; otherwise, 1 plus the maximum depth of its two children
	**************************************************************************/
	template<typename T>
	int KdTree<T>::get_depth_rec(int node_index) const
	{
		KdTreeNode const &node{ m_nodes[node_index] };
		if (node.is_leaf())
		{
			return 1;
		}
		int const leftIndex{ node_index + 1 };
		int const rightIndex{ node.next_child() };
		int const leftDepth{ get_depth_rec(leftIndex) };
		int const rightDepth{ get_depth_rec(rightIndex) };
		return 1 + (leftDepth > rightDepth ? leftDepth : rightDepth);
	}
}
