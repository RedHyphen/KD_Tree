/**************************************************************************
 * @file
 * shapes.cpp
 * @author
 * Low Yue Jun, yuejun.low, yuejun.low@digipen.edu
 * @date
 * 2025/07/13 (YYYY/MM/DD)
 * @brief
 * This source file implements the functions for graphical geometric shapes.
 * Below are the provided shapes:
 * - Aabb
 * - Frustum
 * - Plane
 * - Ray
 * - Segment
 * - Sphere
 * - Triangle
 * @copyright
 * Copyright (C) 2025 DigiPen Institute of Technology.
 ***************************************************************************/
#include "Shapes.hpp"
#include "Stats.hpp"
#include "PRNG.h"

namespace
{
	constexpr float cEpsilon = 1e-5f;
}

namespace CS350
{
	/**************
	*
	*    AABB
	*
	**************/
	/**************************************************************************
	 * @brief
	 * Constructs the AABB container with specified values
	 * @param m_min
	 * Minimum coordinates of the AABB container
	 * @param m_max
	 * Maximum coordinates of the AABB container
	 * @return
	 * AABB container with specified values
	***************************************************************************/
	Aabb::Aabb(glm::vec3 const &min_point, glm::vec3 const &max_point) : min{ min_point }, max{ max_point }
	{
	}

	/**************************************************************************
	 * @brief
	 * Creates an AABB container using the speicified data
	 * @param data
	 * Pointer to the data of the AABB container
	 * @param count
	 * Number of vertices of the AABB container
	 * If this is not 8 it's wrong
	 * @return
	 * AABB container
	***************************************************************************/
	Aabb::Aabb(glm::vec3 const *points, size_t count) : min{}, max{}
	{
		if (count == 0)
		{
			return;
		}

		glm::vec3 p0{ glm::vec3(glm::vec4(points[0], 1.f)) };
		min = max = p0;

		for (size_t i{ 1 }; i < count; ++i)
		{
			glm::vec3 pt{ glm::vec3(glm::vec4(points[i], 1.f)) };
			min = glm::min(min, pt);
			max = glm::max(max, pt);
		}
	}

	/**************************************************************************
	 * @brief
	 * Creates an AABB container using the specified data and applies transform
	 * @param points
	 * Pointer to the AABB vertex data
	 * @param count
	 * Number of vertices (should be 8)
	 * @param transform
	 * Model-to-world transform matrix
	 * @return
	 * AABB container
	 **************************************************************************/
	Aabb::Aabb(glm::vec3 const *points, size_t count, const glm::mat4 &transform)
		: min{}, max{}
	{
		std::vector<glm::vec3> transformed(count);
		for (size_t i{}; i < count; ++i)
		{
			transformed[i] = glm::vec3{ transform * glm::vec4{ points[i], 1.f } };
		}

		*this = Aabb(transformed.data(), count);
	}

	/**************************************************************************
	 * @brief
	 * Constructs a transformed AABB by applying a matrix to the corners
	 *
	 * @param bv
	 * The original AABB to transform
	 * @param transform
	 * Model-to-world transform matrix
	 **************************************************************************/
	Aabb::Aabb(Aabb const &bv, glm::mat4 const &transform) : min{}, max{}
	{
		glm::vec3 corners[8] = {
			glm::vec3{ bv.min.x, bv.min.y, bv.min.z },
			glm::vec3{ bv.min.x, bv.min.y, bv.max.z },
			glm::vec3{ bv.min.x, bv.max.y, bv.min.z },
			glm::vec3{ bv.min.x, bv.max.y, bv.max.z },
			glm::vec3{ bv.max.x, bv.min.y, bv.min.z },
			glm::vec3{ bv.max.x, bv.min.y, bv.max.z },
			glm::vec3{ bv.max.x, bv.max.y, bv.min.z },
			glm::vec3{ bv.max.x, bv.max.y, bv.max.z }
		};

		glm::vec3 p0{ glm::vec3{ transform * glm::vec4{ corners[0], 1.f } } };
		min = max = p0;

		for (size_t i{ 1 }; i < 8; ++i)
		{
			glm::vec3 pt{ glm::vec3{ transform * glm::vec4{ corners[i], 1.f } } };
			min = glm::min(min, pt);
			max = glm::max(max, pt);
		}
	}

	/**************************************************************************
	 * @brief
	 * Constructs a new AABB that encapsulates two given AABBs
	 *
	 * @param lhs
	 * First AABB
	 * @param rhs
	 * Second AABB
	 **************************************************************************/
	Aabb::Aabb(Aabb const &lhs, Aabb const &rhs)
		: min{ glm::min(lhs.min, rhs.min) },
		max{ glm::max(lhs.max, rhs.max) }
	{
	}

	/**************************************************************************
	 * @brief
	 * Creates an AABB container in world coordinates
	 * @param transform
	 * Model -> World transform
	 * @return
	 * AABB container in world coordinates
	***************************************************************************/
	Aabb Aabb::transform(glm::mat4 const &m2w) const
	{
		auto makeCorner = [&](size_t i)
			{
				return glm::vec3{
					static_cast<bool>(i & 1) ? max.x : min.x,
					static_cast<bool>(i & 2) ? max.y : min.y,
					static_cast<bool>(i & 4) ? max.z : min.z
				};
			};

		glm::vec3 t0 = glm::vec3(m2w * glm::vec4(makeCorner(0), 1.0f));
		glm::vec3 newMin{ t0 };
		glm::vec3 newMax{ t0 };

		for (size_t i{ 1 }; i < 8; ++i)
		{
			glm::vec3 c = makeCorner(i);
			glm::vec3 t = glm::vec3(m2w * glm::vec4(c, 1.0f));
			newMin = glm::min(newMin, t);
			newMax = glm::max(newMax, t);
		}

		return Aabb{ newMin, newMax };
	}

	/**************************************************************************
	 * @brief
	 * Checks for intersection between the AABB container and a point
	 * @param point
	 * Point to check intersection with
	 * @return
	 * True if intersecting else false
	***************************************************************************/
	bool Aabb::intersects(glm::vec3 pt) const
	{
		return (pt.x >= min.x && pt.x <= max.x &&
			pt.y >= min.y && pt.y <= max.y &&
			pt.z >= min.z && pt.z <= max.z);
	}

	/**************************************************************************
	 * @brief
	 * Checks for intersection between the AABB container and another
	 * @param other
	 * AABB container to check intersection with
	 * @return
	 * True if intersecting else false
	***************************************************************************/
	bool Aabb::intersects(Aabb const &rhs) const
	{
		return (this->min.x <= rhs.max.x && this->max.x >= rhs.min.x &&
			this->min.y <= rhs.max.y && this->max.y >= rhs.min.y &&
			this->min.z <= rhs.max.z && this->max.z >= rhs.min.z);
	}

	/**************************************************************************
	 * @brief
	 * Computes the surface area of the AABB
	 *
	 * @return
	 * Total surface area
	 **************************************************************************/
	float Aabb::surface_area() const
	{
		glm::vec3 extent{ max - min };
		return 2.0f * (extent.x * extent.y + extent.y * extent.z + extent.z * extent.x);
	}

	/**************************************************************************
	 * @brief
	 * Computes the volume of the AABB
	 *
	 * @return
	 * Total volume
	 **************************************************************************/
	float Aabb::volume() const
	{
		glm::vec3 extent{ max - min };
		return extent.x * extent.y * extent.z;
	}

	/**************************************************************************
	 * @brief
	 * Gets the center of the AABB container
	 * @return
	 * Position of the center of the AABB container
	***************************************************************************/
	glm::vec3 Aabb::get_center() const
	{
		return (min + max) * 0.5f;
	}

	/**************************************************************************
	 * @brief
	 * Gets the extents of each axis of the AABB container
	 * @return
	 * Vec3 returning the x/y/z extents of the AABB container
	***************************************************************************/
	glm::vec3 Aabb::get_extents() const
	{
		return (max - min);
	}

	/**************************************************************************
	 * @brief
	 * Returns the index of the longest axis of the AABB
	 *
	 * @return
	 * 0 = x-axis, 1 = y-axis, 2 = z-axis
	 **************************************************************************/
	int Aabb::longest_axis() const
	{
		glm::vec3 extent{ max - min };

		if (extent.x > extent.y && extent.x > extent.z)
		{
			return 0;
		}
		if (extent.y > extent.z)
		{
			return 1;
		}
		return 2;
	}

	/**************
	*
	*    Frustum
	*
	**************/
	/**************************************************************************
	 * @brief
	 * Constructs the frustum with specified values
	 * @param normals
	 * The 6 normals of the frustum planes
	 * @param ds
	 * The 6 constants of the frustum planes
	 * @return
	 * Frustum with specified values
	***************************************************************************/
	Frustum::Frustum(std::array<glm::vec3, f_sides> const &f_normals, std::array<float, f_sides> const &f_dists) : normals(f_normals), dists(f_dists)
	{
	}

	/**************************************************************************
	 * @brief
	 * Constructs a view frustum from a view-projection matrix by extracting
	 * six plane equations (in world space) from the VP matrix
	 *
	 * @param vp
	 * The view-projection matrix
	 **************************************************************************/
	Frustum::Frustum(glm::mat4 const &vp)
		: normals(std::array<glm::vec3, f_sides>{}),
		dists(std::array<float, f_sides>{})
	{
		glm::vec4 row0{ vp[0][0], vp[1][0], vp[2][0], vp[3][0] };
		glm::vec4 row1{ vp[0][1], vp[1][1], vp[2][1], vp[3][1] };
		glm::vec4 row2{ vp[0][2], vp[1][2], vp[2][2], vp[3][2] };
		glm::vec4 row3{ vp[0][3], vp[1][3], vp[2][3], vp[3][3] };

		std::array<glm::vec4, f_sides> eqs{
			row3 + row0,  // left
			row3 - row0,  // right
			row3 + row1,  // bottom
			row3 - row1,  // top
			row3 + row2,  // near
			row3 - row2   // far
		};

		for (size_t i{}; i < f_sides; ++i)
		{
			glm::vec4 p{ -eqs[i] };
			glm::vec3 n{ p.x, p.y, p.z };
			float len{ glm::length(n) };
			normals[i] = n / len;
			dists[i] = -p.w / len;
		}
	}


	/**************************************************************************
	 * @brief
	 * Checks if sphere is inside/intersection/outside the frustum
	 * @param sphere
	 * Sphere to check intersection with
	 * @return
	 * Determines if the sphere is inside/intersection/outside the frustum
	***************************************************************************/
	CS350::SideResult CS350::Frustum::classify(Sphere const &sphere) const
	{
		SideResult result{ eINSIDE };

		for (size_t i{}; i < f_sides; ++i)
		{
			Plane P{ normals[i], dists[i] };
			SideResult side{ P.classify(sphere) };

			if (side == eOUTSIDE)
			{
				return eOUTSIDE;
			}

			if (side == eINTERSECTING)
			{
				result = eINTERSECTING;
			}
		}

		return result;
	}


	/**************************************************************************
	 * @brief
	 * Checks if AABB container is inside/intersection/outside the frustum
	 * @param AABB
	 * AABB container to check intersection with
	 * @return
	 * Determines if the AABB container is inside/intersection/outside
	 * the frustum
	***************************************************************************/
	SideResult Frustum::classify(Aabb const &aabb) const
	{
		SideResult result{ eINSIDE };
		//Stats::Instance().frustumVsAabb++;

		for (size_t i{}; i < f_sides; ++i)
		{
			Plane P{ normals[i], dists[i] };
			SideResult side{ P.classify(aabb) };

			if (side == eOUTSIDE)
			{
				return eOUTSIDE;
			}

			if (side == eINTERSECTING)
			{
				result = eINTERSECTING;
			}
		}

		return result;
	}

	/**************
	*
	*    Line
	*
	**************/
	/**************************************************************************
	 * @brief
	 * Constructs a line
	 * @return
	 * A line
	 *
	 * This class exists to fulfill Logging.cpp definitions
	***************************************************************************/
	Line::Line(glm::vec3 const &s_start, glm::vec3 const &s_dir) : start{ s_start }, dir{ s_dir }
	{
	}

	glm::vec3 Line::evaluate(float t) const
	{
		return start + t * dir;
	}

	/**************
	*
	*    Plane
	*
	**************/
	/**************************************************************************
	 * @brief
	 * Constructs a plane from a triangle by computing its normal and d value
	 *
	 * @param triangle
	 * The triangle defining the plane
	 **************************************************************************/
	Plane::Plane(Triangle const &triangle)
		: normal(glm::normalize(glm::cross(triangle[1] - triangle[0], triangle[2] - triangle[0]))),
		dot_result(glm::dot(normal, triangle[0]))
	{
	}

	/**************************************************************************
	 * @brief
	 * Constructs the plane with specified values
	 * @param normal
	 * The normal of the plane
	 * @param d
	 * The constant of the plane
	 * @return
	 * Plane with specified values
	***************************************************************************/
	Plane::Plane(glm::vec3 const &p_normal, float p_d) : normal{ p_normal }, dot_result{ p_d }
	{
	}

	/**************************************************************************
	 * @brief
	 * Constructs the plane with specified values
	 * @param point
	 * The point the plane lies on
	 * @param normal
	 * The normal of the plane
	 * @return
	 * Plane with calculated d value and specified normal
	***************************************************************************/
	Plane::Plane(glm::vec3 const &p_point, glm::vec3 const &p_normal) : normal(glm::normalize(p_normal)), dot_result(glm::dot(p_point, normal))
	{
	}

	/**************************************************************************
	 * @brief
	 * Computes the signed distance from a point to the plane
	 *
	 * @param pt
	 * The point from which the distance to the plane is measured
	 *
	 * @return
	 * Positive if on the side pointed by the normal, negative otherwise
	 **************************************************************************/
	float Plane::distance(glm::vec3 pt) const
	{
		return glm::dot(normal, pt) - dot_result;
	}


	/**************************************************************************
	 * @brief
	 * Computes the closest point on this plane to a given point in space
	 * @param point
	 * The point in 3D space
	 * @return
	 * The point on the plane closest to specified point
	 ***************************************************************************/
	glm::vec3 Plane::closest_point(glm::vec3 pt) const
	{
		float t{ glm::dot(normal, pt) - dot_result };
		return pt - t * normal;
	}

	/**************************************************************************
	 * @brief
	 * Checks if point is inside/intersection/outside the plane
	 * @param point
	 * Point to check intersection with
	 * @return
	 * Determines if the point is inside/intersection/outside the plane
	***************************************************************************/
	SideResult Plane::classify(glm::vec3 pt) const
	{
		float disp{ glm::dot(normal, pt) - dot_result };
		if (disp > cEpsilon)
		{
			return eOUTSIDE;
		}
		if (disp < -cEpsilon)
		{
			return eINSIDE;
		}
		return eINTERSECTING;
	}

	/**************************************************************************
	 * @brief
	 * Checks if triangle is inside/intersection/outside the plane
	 * @param tri
	 * Triangle to check intersection with
	 * @return
	 * Determines if the triangle is inside/intersection/outside the plane
	***************************************************************************/
	SideResult Plane::classify(Triangle const &tri) const
	{
		SideResult r0{ classify(tri[0]) };
		SideResult r1{ classify(tri[1]) };
		SideResult r2{ classify(tri[2]) };

		if (r0 == r1 && (r2 == r0 || r2 == eINTERSECTING))
		{
			return r0;
		}

		if (r0 == r2 && (r1 == r0 || r1 == eINTERSECTING))
		{
			return r0;
		}

		if (r1 == r2 && (r0 == r1 || r0 == eINTERSECTING))
		{
			return r1;
		}

		return eINTERSECTING;
	}

	/**************************************************************************
	 * @brief
	 * Checks if AABB container is inside/intersection/outside the plane
	 * @param aabb
	 * AABB container to check intersection with
	 * @return
	 * Determines if the aabb container is inside/intersection/outside the plane
	***************************************************************************/
	SideResult Plane::classify(Aabb const &aabb) const
	{
		glm::vec3 c{ (aabb.min + aabb.max) * 0.5f };
		// Width - Height - Thickness
		glm::vec3 extent{ (aabb.max - aabb.min) * 0.5f };
		float r{ glm::abs(extent.x * normal.x)
			+ glm::abs(extent.y * normal.y)
			+ glm::abs(extent.z * normal.z) };

		float dist{ glm::dot(normal, c) - dot_result };

		if (dist > r)
		{
			return eOUTSIDE;
		} if (dist < -r)
		{
			return eINSIDE;
		}
		return eINTERSECTING;
	}

	/**************************************************************************
	 * @brief
	 * Checks if sphere is inside/intersection/outside the plane
	 * @param sphere
	 * Sphere to check intersection with
	 * @return
	 * Determines if the sphere is inside/intersection/outside the plane
	***************************************************************************/
	SideResult Plane::classify(Sphere const &sphere) const
	{
		float disp{ glm::dot(normal, sphere.center) - dot_result };
		if (disp > sphere.radius + cEpsilon)
		{
			return eOUTSIDE;
		}
		if (disp < -sphere.radius - cEpsilon)
		{
			return eINSIDE;
		}
		return eINTERSECTING;
	}

	/**************************************************************************
	 * @brief
	 * Returns a point on the plane.  Since n·x = d, x = n * d satisfies it.
	 ***************************************************************************/
	glm::vec3 Plane::get_point() const
	{
		// normal is unit‐length (guaranteed by that ctor), so scaling by p_d
		// gives n·(n * d) = d.
		return normal * dot_result;
	}

	/**************
	*
	*    Ray
	*
	**************/
	/**************************************************************************
	 * @brief
	 * Constructs the ray with specified values
	 * @param point
	 * The point the ray originates from
	 * @param v
	 * The directional vector of the ray
	 * @return
	 * Ray with specified values
	***************************************************************************/
	Ray::Ray(glm::vec3 const &r_start, glm::vec3 const &r_dir) : start(r_start), dir(r_dir)
	{
	}

	/**************************************************************************
	 * @brief
	 * Evaluates a point along the ray at parameter t
	 *
	 * @param t
	 * The scalar value along the ray direction
	 *
	 * @return
	 * The point on the ray at parameter t
	 **************************************************************************/
	glm::vec3 Ray::at(float t) const
	{
		return start + t * dir;
	}

	glm::vec3 Ray::evaluate(float t)const
	{
		return start + t * dir;
	}

	/**************************************************************************
	 * @brief
	 * Checks if the ray is intersecting with the plane
	 * @param plane
	 * Plane to check intersection with
	 * @return
	 * Time units before intersection with plane.
	 * If no intersection, -1 is returned as impossible intersection
	***************************************************************************/
	Ray::Intersection Ray::intersect(Plane const &plane) const
	{
		float nv{ glm::dot(plane.normal, dir) };
		if (glm::abs(nv) < cEpsilon)
		{
			return -1.f;
		}

		float t{ (plane.dot_result - glm::dot(plane.normal, start)) / nv };
		if (t < cEpsilon)
		{
			return -1.f;
		}

		return t;
	}

	/**************************************************************************
	 * @brief
	 * Checks if the ray is intersecting with the AABB container
	 * @param aabb
	 * AABB container to check intersection with
	 * @return
	 * Time units before intersection with AABB container.
	 * If no intersection, -1 is returned as impossible intersection
	***************************************************************************/
	Ray::Intersection Ray::intersect(Aabb const &aabb) const
	{
		//Stats::Instance().rayVsAabb++;
		Stats::instance().ray_vs_aabb++;

		glm::vec3 t1{ (aabb.min - start) / dir };
		glm::vec3 t2{ (aabb.max - start) / dir };

		glm::vec3 tmin3{ glm::min(t1, t2) };
		glm::vec3 tmax3{ glm::max(t1, t2) };

		float tmin{ glm::max(glm::max(tmin3.x, tmin3.y), tmin3.z) };
		float tmax{ glm::min(glm::min(tmax3.x, tmax3.y), tmax3.z) };

		if (tmax < tmin || tmax < cEpsilon)
		{
			return -1.f;
		}
		Stats::instance().ray_vs_aabb_positive++;
		if (tmin < cEpsilon)
		{
			return 0.f;
		}

		return tmin;
	}

	/**************************************************************************
	 * @brief
	 * Checks if the ray is intersecting with the sphere
	 * @param sphere
	 * Sphere to check intersection with
	 * @return
	 * Time units before intersection with the sphere.
	 * If no intersection, -1 is returned as impossible intersection
	***************************************************************************/
	Ray::Intersection Ray::intersect(Sphere const &sphere) const
	{
		glm::vec3 pc{ start - sphere.center };

		float radius2{ sphere.radius * sphere.radius };
		float dist2{ glm::dot(pc, pc) };

		// Scenario where ray originates within sphere
		if (dist2 <= radius2)
		{
			return 0.f;
		}

		float a{ glm::dot(dir, dir) };
		float b{ 2.f * glm::dot(pc, dir) };
		float c{ glm::dot(pc, pc) - sphere.radius * sphere.radius };

		float disc{ b * b - 4.f * a * c };
		if (disc < cEpsilon)
		{
			return -1.f;
		}

		float sqrtd{ glm::sqrt(disc) };
		float inv2a{ 1.f / (2.0f * a) };

		float t0{ (-b - sqrtd) * inv2a };
		float t1{ (-b + sqrtd) * inv2a };
		float tmin{ glm::min(t0, t1) };

		if (tmin > cEpsilon)
		{
			return tmin;
		}

		return -1.f;
	}

	/**************************************************************************
	 * @brief
	 * Checks if the ray is intersecting with the triangle plane
	 * @param tri
	 * Triangle to check intersection with
	 * @return
	 * Time units before intersection with the triangle plane.
	 * If no intersection, -1 is returned as impossible intersection
	***************************************************************************/
	Ray::Intersection Ray::intersect(Triangle const &tri) const
	{
		glm::vec3 pq{ -dir };
		glm::vec3 ba{ tri[1] - tri[0] };
		glm::vec3 ca{ tri[2] - tri[0] };
		glm::vec3 pa{ start - tri[0] };

		Stats::instance().ray_vs_triangle++;

		float d{ glm::determinant(glm::mat3{pq, ba, ca}) };
		if (glm::abs(d) < cEpsilon)
		{
			return -1.f;
		}

		float invd{ 1.f / d };
		float w{ glm::determinant(glm::mat3{pq, ba, pa}) * invd };
		float v{ glm::determinant(glm::mat3{pq, pa, ca}) * invd };
		float t{ glm::determinant(glm::mat3{pa, ba, ca}) * invd };

		// 0 >= v >= 1, w >= 0, t >= 0
		if (v < -cEpsilon || v > 1.f || w < cEpsilon || v + w > 1.f || t < cEpsilon)
		{
			return -1.f;
		}
		Stats::instance().ray_vs_triangle_positive++;
		return t;
	}

	/**************
	*
	*    Segment
	*
	**************/
	/**************************************************************************
	 * @brief
	 * Constructs the segment with specified values
	 * @param start
	 * The point the segment originates from
	 * @param end
	 * The point the segment ends at
	 * @return
	 * Segment with specified values
	***************************************************************************/
	Segment::Segment(glm::vec3 const &start, glm::vec3 const &end) : points{ std::array<glm::vec3, 2>{start, end} }
	{
	}

	/**************************************************************************
	 * @brief
	 * Determines the closest point on the segment with another segment
	 * @param other
	 * Segment to check points with
	 * @return
	 * If segment is a point, returns original point of segment
	 * Calculated point which is closest to the other segment
	***************************************************************************/
	glm::vec3 Segment::closest(Segment const &rhs) const
	{
		glm::vec3 v{ points[1] - points[0] };
		glm::vec3 w{ rhs[1] - rhs[0] };
		glm::vec3 k{ points[0] - rhs[0] };

		// If current segment is a point
		if (glm::dot(v, v) < cEpsilon)
		{
			return points[0];
		}

		float a{ glm::dot(v, v) };
		float b{ glm::dot(v, w) };
		float c{ glm::dot(w, w) };
		float d{ glm::dot(v, k) };
		float e{ glm::dot(w, k) };

		float denom{ b * b - a * c };
		float t{};

		if (glm::abs(denom) >= cEpsilon)
		{
			t = (b * d - a * e) / denom;
		}

		t = glm::clamp(t, 0.f, 1.f);

		float s{ (-d + b * t) / a };
		s = glm::clamp(s, 0.f, 1.f);

		return points[0] + s * v;
	}

	/**************************************************************************
	 * @brief
	 * Determines the closest distance between the segment and a point
	 * @param pt
	 * Point to check distance from the segment
	 * @return
	 * Closest distance between the segment and the point
	 **************************************************************************/
	float Segment::distance(glm::vec3 pt) const
	{
		glm::vec3 ab{ points[1] - points[0] };
		float t{ glm::dot(pt - points[0], ab) / glm::dot(ab, ab) };
		t = glm::clamp(t, 0.f, 1.f);

		glm::vec3 closest{ points[0] + t * ab };
		return glm::length(pt - closest);
	}

	/**************************************************************************
	 * @brief
	 * Evaluates a point along the segment at parameter t
	 *
	 * @param t
	 * The scalar value along the segment direction (clamped between 0 and 1)
	 *
	 * @return
	 * The point on the segment at parameter t
	 **************************************************************************/
	glm::vec3 Segment::at(float t) const
	{
		return points[0] + t * (points[1] - points[0]);
	}

	/**************************************************************************
	 * @brief
	 * Returns the directional vector of the segment
	 *
	 * @return
	 * The vector pointing from the start to the end of the segment
	 **************************************************************************/
	glm::vec3 Segment::dir() const
	{
		return points[1] - points[0];
	}

	/**************************************************************************
	 * @brief
	 * Read only accessor to retrieve point of the Segment
	 * @param i
	 * count of point
	 * @return
	 * Read only specified point
	***************************************************************************/
	glm::vec3 const &Segment::operator[](int index) const
	{
		return points[index];
	}

	/**************************************************************************
	 * @brief
	 * Write accessor to change point of the Segment
	 * @param i
	 * count of point
	 * @return
	 * Specified point
	***************************************************************************/
	glm::vec3 &Segment::operator[](int index)
	{
		return points[index];
	}

	/**************
	*
	*    Sphere
	*
	**************/
	/**************************************************************************
	 * @brief
	 * Constructs the sphere with specified values
	 * @param center
	 * The center of the sphere
	 * @param radius
	 * The radius of the sphere
	 * @return
	 * Sphere with specified values
	***************************************************************************/
	Sphere::Sphere(glm::vec3 const &s_center, float s_radius) : center{ s_center }, radius{ s_radius }
	{
	}

	/**************************************************************************
	 * @brief
	 * Determines if a point is within the sphere
	 * @param point
	 * Point to check with
	 * @return
	 * True if point is within sphere, else false
	***************************************************************************/
	bool Sphere::contains(glm::vec3 pt) const
	{
		glm::vec3 dist{ center - pt };
		return glm::length2(dist) <= radius * radius;
	}

	/**************************************************************************
	 * @brief
	 * Determines if another sphere is intersecting with current sphere
	 * @param sphere
	 * Sphere to check with
	 * @return
	 * True if sphere is intersecting with current sphere, else false
	***************************************************************************/
	bool Sphere::intersects(Sphere const &rhs) const
	{
		glm::vec3 dist{ center - rhs.center };
		float rTotal{ this->radius + rhs.radius };
		return glm::length2(dist) <= rTotal * rTotal;
	}

	/**************************************************************************
	 * @brief
	 * Creates a sphere at the average of all points and uses the maximum
	 * distance from the assumed center as the radius
	 * @param pos
	 * Pointer to all positions of vertices within the mesh
	 * @param count
	 * Number of vertices within the mesh
	 * @return
	 * Sphere created via the centroid method
	***************************************************************************/
	Sphere Sphere::centroid(glm::vec3 const *points, size_t count)
	{
		// 1st pass
		glm::vec3 center{ 0.0f };
		if (count == 0)
		{
			return Sphere(center, 0.0f);
		}

		for (size_t i{}; i < count; ++i)
		{
			center += points[i];
		}

		// Avg of all points
		center /= static_cast<float>(count);

		float maxd2{};
		for (size_t i{}; i < count; ++i)
		{
			float d2{ glm::length2(points[i] - center) };
			maxd2 = (d2 > maxd2) ? d2 : maxd2;
		}

		return Sphere{ center, glm::sqrt(maxd2) };
	}

	/**************************************************************************
	 * @brief
	 * Creates a sphere at the average of all points and uses the maximum
	 * distance from the assumed center as the radius
	 * @param pos
	 * Pointer to all positions of vertices within the mesh
	 * @param count
	 * Number of vertices within the mesh
	 * @param transform
	 * Model -> World transform
	 * @return
	 * Sphere created via the centroid method in world space
	***************************************************************************/
	Sphere Sphere::centroid(glm::vec3 const *points, size_t count, glm::mat4 const &transform)
	{
		// Precomputation
		std::vector<glm::vec3> pts(count);
		for (size_t i{}; i < count; ++i)
		{
			pts[i] = glm::vec3{ transform * glm::vec4{points[i], 1.f} };
		}

		return Sphere::centroid(pts.data(), count);
	}

	/**************************************************************************
	 * @brief
	 * Creates a sphere using the ritters method
	 * @param pos
	 * Pointer to all positions of vertices within the mesh
	 * @param count
	 * Number of vertices within the mesh
	 * @return
	 * Sphere created via the ritters method
	***************************************************************************/
	Sphere Sphere::ritters(glm::vec3 const *points, size_t count)
	{
		if (count == 0)
		{
			return Sphere{ glm::vec3{0.f}, 0.f };
		}

		size_t minX = 0;
		size_t maxX = 0;
		size_t minY = 0;
		size_t maxY = 0;
		size_t minZ = 0;
		size_t maxZ = 0;

		for (size_t i{ 1 }; i < count; ++i)
		{
			if (points[i].x < points[minX].x)
			{
				minX = i;
			}
			if (points[i].x > points[maxX].x)
			{
				maxX = i;
			}
			if (points[i].y < points[minY].y)
			{
				minY = i;
			}
			if (points[i].y > points[maxY].y)
			{
				maxY = i;
			}
			if (points[i].z < points[minZ].z)
			{
				minZ = i;
			}
			if (points[i].z > points[maxZ].z)
			{
				maxZ = i;
			}
		}

		glm::vec3 d2{ glm::length2(points[maxX] - points[minX]) ,
			glm::length2(points[maxY] - points[minY]) ,
			glm::length2(points[maxZ] - points[minZ]) };
		size_t idx1{};
		size_t idx2{};

		if (d2.x >= d2.y && d2.x >= d2.z)
		{
			idx1 = minX;
			idx2 = maxX;
		}
		else if (d2.y >= d2.x && d2.y >= d2.z)
		{
			idx1 = minY;
			idx2 = maxY;
		}
		else
		{
			idx1 = minZ;
			idx2 = maxZ;
		}

		glm::vec3 p1 = points[idx1];
		glm::vec3 p2 = points[idx2];

		glm::vec3 center = (p1 + p2) * 0.5f;
		float radius = glm::length(p2 - p1) * 0.5f;
		Sphere best{ center, radius };

		for (size_t i{}; i < count; ++i)
		{
			glm::vec3 pt = points[i];
			if (!best.contains(pt))
			{
				glm::vec3 diff = pt - best.center;
				float dist2 = glm::length2(diff);
				float dist = glm::sqrt(dist2);
				float newRadius = 0.5f * (best.radius + dist);

				if (dist > 0.0f)
				{
					best.center += diff * ((dist - best.radius) / (2.0f * dist));
				}
				best.radius = newRadius;
			}
		}
		return best;
	}


	/**************************************************************************
	 * @brief
	 * Creates a sphere using the ritters method
	 * @param pos
	 * Pointer to all positions of vertices within the mesh
	 * @param count
	 * Number of vertices within the mesh
	 * @param transform
	 * Model -> World transform
	 * @return
	 * Sphere created via the centroid method
	***************************************************************************/
	Sphere Sphere::ritters(glm::vec3 const *points, size_t count, glm::mat4 const &transform)
	{
		// Precomputation
		std::vector<glm::vec3> pts(count);
		for (size_t i{}; i < count; ++i)
		{
			pts[i] = glm::vec3{ transform * glm::vec4{ points[i], 1.f } };
		}

		return Sphere::ritters(pts.data(), count);
	}

	/**************************************************************************
	 * @brief
	 * Creates a sphere using the ritters method. Then shrinks the sphere to
	 * best fit all the points using a random point based on the number of
	 * iterations specified by the user
	 * @param pos
	 * Pointer to all positions of vertices within the mesh
	 * @param count
	 * Number of vertices within the mesh
	 * @param it
	 * Number of iterations to be performed
	 * @param shrink
	 * The factor < 1.0 by which to initially shrink the radius each iteration.
	 * @return
	 * Sphere created via the iterative method
	***************************************************************************/
	Sphere Sphere::iterative(glm::vec3 const *points, size_t count, size_t it, float shrink)
	{
		if (count == 0)
		{
			return Sphere{ glm::vec3{0.f}, 0.f };
		}

		// Start with a ritters sphere
		Sphere best{ Sphere::ritters(points, count) };

		std::vector<size_t> indices(count);
		for (size_t i{}; i < count; ++i)
		{
			indices[i] = i;
		}

		for (size_t i{ count - 1 }; i > 0; --i)
		{
			size_t j = static_cast<size_t>(CS170::Utils::Random(0, static_cast<int>(i)));
			std::swap(indices[i], indices[j]);
		}

		for (size_t iter{}; iter < it; ++iter)
		{
			Sphere s{ best.center, best.radius * shrink };

			for (size_t idx : indices)
			{
				glm::vec3 p{ points[idx] };
				glm::vec3 diff{ p - s.center };
				float dist2{ glm::length2(diff) };
				float r2{ s.radius * s.radius };
				if (dist2 > r2)
				{
					float dist{ glm::sqrt(dist2) };
					float newR{ (s.radius + dist) * 0.5f };
					s.center += diff * ((dist - s.radius) / (2.f * dist));
					s.radius = newR;
				}
			}

			if (s.radius < best.radius)
			{
				best = s;
			}
		}
		return best;
	}

	/**************************************************************************
	 * @brief
	 * Creates a sphere using the ritters method. Then shrinks the sphere to
	 * best fit all the points using a random point based on the number of
	 * iterations specified by the user
	 * @param pos
	 * Pointer to all positions of vertices within the mesh
	 * @param count
	 * Number of vertices within the mesh
	 * @param it
	 * Number of iterations to be performed
	 * @param shrink
	 * The factor < 1.0 by which to initially shrink the radius each iteration.
	 * @param transform
	 * Model -> World transform
	 * @return
	 * Sphere created via the iterative method
	***************************************************************************/
	Sphere Sphere::iterative(glm::vec3 const *points, size_t count, size_t it, float shrink, glm::mat4 const &transform)
	{
		// Precomputation
		std::vector<glm::vec3> pts(count);
		for (size_t i{}; i < count; ++i)
		{
			pts[i] = glm::vec3{ transform * glm::vec4{points[i], 1.f} };
		}

		return iterative(pts.data(), count, it, shrink);
	}

	/**************
	*
	*    Triangle
	*
	**************/
	/**************************************************************************
	 * @brief
	 * Constructs the trignale with specified values
	 * @param p0
	 * First vertex of the triangle
	 * @param p1
	 * Second vertex of the triangle
	 * @param p2
	 * Third vertex of the triangle
	 * @return
	 * Triangle with specified values
	***************************************************************************/
	Triangle::Triangle(glm::vec3 const &a, glm::vec3 const &b, glm::vec3 const &c)
		: points(std::array<glm::vec3, t_sides>{a, b, c})
	{
	}

	/**************************************************************************
	 * @brief
	 * Computes the closest point on the triangle to a given point
	 *
	 * @param pt
	 * The point in space to test against the triangle
	 *
	 * @return
	 * The point on the triangle that is closest to the input point
	 **************************************************************************/
	glm::vec3 Triangle::closest(glm::vec3 pt) const
	{
		glm::vec3 ab{ points[1] - points[0] };
		glm::vec3 ac{ points[2] - points[0] };
		glm::vec3 ap{ pt - points[0] };

		float d1 = glm::dot(ab, ap);
		float d2 = glm::dot(ac, ap);
		if (d1 <= 0.f && d2 <= 0.f)
		{
			return points[0];
		}

		glm::vec3 bp{ pt - points[1] };
		float d3 = glm::dot(ab, bp);
		float d4 = glm::dot(ac, bp);
		if (d3 >= 0.f && d4 <= d3)
		{
			return points[1];
		}

		float vc = d1 * d4 - d3 * d2;
		if (vc <= 0.f && d1 >= 0.f && d3 <= 0.f)
		{
			float v = d1 / (d1 - d3);
			return points[0] + v * ab;
		}

		glm::vec3 cp{ pt - points[2] };
		float d5 = glm::dot(ab, cp);
		float d6 = glm::dot(ac, cp);
		if (d6 >= 0.f && d5 <= d6)
		{
			return points[2];
		}

		float vb = d5 * d2 - d1 * d6;
		if (vb <= 0.f && d2 >= 0.f && d6 <= 0.f)
		{
			float w = d2 / (d2 - d6);
			return points[0] + w * ac;
		}

		float va = d3 * d6 - d5 * d4;
		if (va <= 0.f && (d4 - d3) >= 0.f && (d5 - d6) >= 0.f)
		{
			float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
			return points[1] + w * (points[2] - points[1]);
		}

		float denom = 1.f / (va + vb + vc);
		float v = vb * denom;
		float w = vc * denom;
		return points[0] + ab * v + ac * w;
	}

	/**************************************************************************
	 * @brief
	 * Inverts the winding order of the triangle
	 **************************************************************************/
	void Triangle::invert()
	{
		std::swap(points[1], points[2]);
	}

	/**************************************************************************
	 * @brief
	 * Computes the normal vector of the triangle
	 *
	 * @return
	 * A normalized vector perpendicular to the triangle's surface
	 **************************************************************************/
	glm::vec3 Triangle::normal() const
	{
		return glm::normalize(glm::cross(points[1] - points[0], points[2] - points[0]));
	}

	/**************************************************************************
	 * @brief
	 * Read only accessor to retrieve vertex of the triangle
	 * @param i
	 * count of vertex
	 * @return
	 * Read only specified vertex
	***************************************************************************/
	glm::vec3 const &Triangle::operator[](int index) const
	{
		return points[index];
	}

	/**************************************************************************
	 * @brief
	 * Write accessor to change vertex of the triangle
	 * @param i
	 * count of vertex
	 * @return
	 * Specified vertex
	***************************************************************************/
	glm::vec3 &Triangle::operator[](int index)
	{
		return points[index];
	}

	/**************************************************************************
	 * @brief
	 * Computes the surface area of the triangle
	 *
	 * @return
	 * The area of the triangle
	 **************************************************************************/
	float Triangle::area() const
	{
		glm::vec3 cross = glm::cross(points[1] - points[0], points[2] - points[0]);
		return 0.5f * glm::length(cross);
	}
}