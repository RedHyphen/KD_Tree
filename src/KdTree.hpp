/**************************************************************************
* @file
* KdTree.hpp
* @author
* Low Yue Jun, yuejun.low, yuejun.low@digipen.edu
* @date
* 2025/07/13 (YYYY/MM/DD)
* @brief
* Declarations for the KD-tree acceleration structure used for spatial
* queries over primitives. Provides:
* - KdTreeConfig: traversal and intersection cost parameters
* - KdTreeNode: packed node data (split/leaf encoding)
* - KdTree<T>: template class for building, querying, and dumping the tree
* @copyright
* Copyright (C) 2025 DigiPen Institute of Technology.
***************************************************************************/
#ifndef KDTREE_HPP
#define KDTREE_HPP

#include "Math.hpp"
#include "Shapes.hpp"
#include "Stats.hpp"
#include "Logging.hpp"

#include <glm/gtc/epsilon.hpp>
#include <vector>
#include <iostream>
#include <functional>
#include <sstream>
#include <limits>

namespace CS350
{
	/**
	 * Construction configuration
	 */
	struct KdTreeConfig
	{
		float cost_traversal = 1.0f;
		float cost_intersection = 80.0f;
		int   max_depth = 5;
		int   min_triangles = 50;
	};

	/**
	 * KDTree Node structure
	 *  Internals: Split, Axis, Right subnode index. (left subnode is next in the array)
	 *  Leafs: Index of first triangle, amount of triangles
	 */
	struct KdTreeNode
	{
		union
		{
			float m_split;              // Split position (internal only)
			unsigned m_start_primitive; // Index of first triangle (leafs only)
		};

		union
		{
			unsigned m_subnode_index;   // Subnode index (30MSB) + Axis (2LSB) (internal only)
			unsigned m_count;           // Amount of triangles (30MSB) + 0b11 (leafs only)
		};

		int next_child() const;
		int primitive_start() const;
		int primitive_count() const;
		int axis() const;
		bool is_internal() const;
		bool is_leaf() const;
		float split() const;
	};


	template <typename T>
	class KdTree
	{
		std::vector<T>          m_triangles; // All recorded triangles (may contain duplicates)
		std::vector<KdTreeNode> m_nodes;     // KDTree nodes
		std::vector<Aabb>       m_aabbs;     // AABBs of nodes (same order)
		KdTreeConfig            m_cfg;       // Configuration
	public:
		void     build(std::vector<T> const &all_triangles);
		T const *get_closest(Ray const &r, float &out_t) const;

		std::ostream &dump(std::ostream &) const;
		std::ostream &dump_graph(std::ostream &) const;

		auto &nodes() const
		{
			return m_nodes;
		}
		auto &aabbs() const
		{
			return m_aabbs;
		}
		bool  empty() const
		{
			return m_triangles.empty();
		}
		auto &cfg() const
		{
			return m_cfg;
		}
		auto &cfg()
		{
			return m_cfg;
		}
		auto &triangles() const
		{
			return m_triangles;
		}
		auto &triangles()
		{
			return m_triangles;
		} // Debug
		int   get_depth() const
		{
			if (m_nodes.empty())
			{
				return -1;
			}
			return get_depth_rec(0) - 1;
		}
		void  get_triangles(size_t node_index, std::vector<T> &out_triangles) const;

	private:
		int get_depth_rec(int node_index) const;
		void buildNode(std::vector<T> const &prims, int depth);
		void traverse_find_closest(Ray const &r, int idx, float &out_t, T const *&best) const;
	};

	template <typename T>
	std::ostream &KdTree<T>::dump(std::ostream &os) const
	{
		std::function<void(int n, int level)> node_dump;
		node_dump = [&](int n, int level)
			{
				auto const &node = m_nodes.at(n);
				std::string tab(level * 2, ' ');
				os << tab << "Node " << n << "[";
				if (node.is_internal())
				{
					os << "internal, "
						<< "SplitPosition at " << char('x' + node.axis())
						<< "=" << node.split()
						<< "]\n";
					node_dump(n + 1, level + 1);
					node_dump(node.next_child(), level + 1);
				}
				else
				{
					os << "leaf, "
						<< node.primitive_start() << ":" << node.primitive_start() + node.primitive_count()
						<< "]\n";
				}
			};
		node_dump(0, 0);
		return os;
	}

	template <typename T>
	std::ostream &KdTree<T>::dump_graph(std::ostream &os) const
	{
		std::function<int(int n)> node_triangle_count;
		node_triangle_count = [&](int n)
			{
				auto const &node = m_nodes.at(n);
				if (node.is_internal())
				{
					return node_triangle_count(n + 1) + node_triangle_count(node.next_child());
				}
				else
				{
					return node.primitive_count();
				}
			};

		std::function<void(int n, int n_parent)> node_dump;
		node_dump = [&](int n, int n_parent)
			{
				std::stringstream s;
				s << "NODE" << n;
				std::string name = s.str();
				os << "\t" << name << "[label=\"";
				auto const &node = m_nodes.at(n);
				if (node.is_internal())
				{
					os << "SplitPosition: " << char('x' + node.axis()) << " at " << node.split() << "\\n"
						<< node_triangle_count(n) << " subtriangles";
				}
				else
				{
					os << node.primitive_count() << " triangles";
				}
				os << "\"];\n";

				// Edges
				if (n)
				{
					s = std::stringstream();
					s << "NODE" << n_parent;
					std::string parent_name = s.str();
					os << "\t" << parent_name << " -> " << name << ";\n";
				}

				// Children
				if (node.is_internal())
				{
					node_dump(n + 1, n);
					node_dump(node.next_child(), n);
				}
			};
		os << "digraph kdtree {\n";
		os << "\tnode[group=\"\", shape=none, style=\"rounded,filled\", fontcolor=\"#101010\"]\n";
		node_dump(0, 0);
		os << "}";
		return os;
	}
}
#include "KdTree.inl"
#endif // KDTREE_HPP
