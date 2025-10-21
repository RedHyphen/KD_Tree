/**************************************************************************
 * @file
 * CS350Loader.cpp
 * @author
 * Low Yue Jun, yuejun.low, yuejun.low@digipen.edu
 * @date
 * 2025/05/31 (YYYY/MM/DD)
 * @brief
 * This source file implements the functions for reading data stored
 * in binary and scene files to load the data required for the map
 * @copyright
 * Copyright (C) 2025 DigiPen Institute of Technology.
 ***************************************************************************/

#include <CS350Loader.hpp>
#include <Logging.hpp>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <limits>
#include <string>

namespace
{
#pragma pack(push, 1)
	// "Clean" way to pack my data for reading of data
	// I have no idea if this is approved, pls do let me know
	struct BinHeader
	{
		char signature[5];
		int vertexCount;
		int indexCount;
		bool positionsPresent;
		bool normalsPresent;
		bool uvsPresent;
	};
#pragma pack(pop)

	/**************************************************************************
	 * @brief
	 * Reads data from input binary file stream to templated type
	 * @param ifs
	 * Binary file stream
	 * @param val
	 * Pass by reference to fill data type
	 * @return
	 * Data read from binary file in templated type
	***************************************************************************/
	template<typename T>
	void ReadVal(std::ifstream &ifs, T &val)
	{
		ifs.read(reinterpret_cast<char *>(&val), sizeof(val));
	}

	/**************************************************************************
	 * @brief
	 * Reads data from input binary file stream to templated type
	 * @param ifs
	 * Binary file stream
	 * @return
	 * Data read from binary file in templated type
	***************************************************************************/
	template<typename T>
	T ReadVal(std::ifstream &ifs)
	{
		T val{};
		ifs.read(reinterpret_cast<char *>(&val), sizeof(val));
		return val;
	}
}

namespace CS350
{
	/**************************************************************************
	 * @brief
	 * Loads the data from the binary file as specified in params.
	 * Follows the specified format for CS350
	 * @param file
	 * File name
	 * @return
	 * Primitive data for meshes
	***************************************************************************/
	CS350PrimitiveData LoadCS350Binary(std::string const &file)
	{
		std::ifstream ifs(file, std::ios::binary);

		if (!ifs.is_open())
		{
			throw std::runtime_error("Failed to open file: " + file + "!");
		}

		BinHeader head{};
		ReadVal(ifs, head);

		if (std::string(head.signature, 5) != "CS350")
		{
			ifs.close();
			throw std::runtime_error("Invalid file signature!");
		}

		CS350PrimitiveData data{};
		if (head.positionsPresent)
		{
			data.positions.reserve(head.vertexCount);
		}
		if (head.normalsPresent)
		{
			data.normals.reserve(head.vertexCount);
		}
		if (head.uvsPresent)
		{
			data.uvs.reserve(head.vertexCount);
		}

		for (int i{}; i < head.vertexCount; ++i)
		{
			if (head.positionsPresent)
			{
				data.positions.push_back(ReadVal<glm::vec3>(ifs));
			}

			if (head.normalsPresent)
			{
				data.normals.push_back(ReadVal<glm::vec3>(ifs));
			}

			if (head.uvsPresent)
			{
				data.uvs.push_back(ReadVal<glm::vec2>(ifs));
			}
		}

		Aabb bv{ data.positions.data(), data.positions.size() };
		data.bvMax = bv.max;
		data.bvMin = bv.min;

		if (head.indexCount > 0)
		{
			int faceCount{ head.indexCount / 3 };
			data.polygons.reserve(faceCount);

			for (int i{}; i < faceCount; ++i)
			{
				CS350::CS350PrimitiveData::Face face{};
				ReadVal(ifs, face);
				data.polygons.push_back(face);
			}
		}

		ifs.close();
		return data;
	}

	/**************************************************************************
	 * @brief
	 * Loads the data from the scene file as specified in params.
	 * Follows the specified format for CS350
	 * @param file
	 * File name
	 * @return
	 * Vector of objects within the scene/map
	***************************************************************************/
	std::vector<CS350::CS350SceneObject> LoadCS350Scene(std::string const &file)
	{
		std::ifstream ifs(file);
		if (!ifs.is_open())
		{
			throw std::runtime_error("Failed to open scene file: " + file);
		}

		std::vector<CS350::CS350SceneObject> sceneObjects{};
		CS350::CS350SceneObject tmp{};

		// Loads on the assumption that the data file is perfect
		while (ifs >> tmp.primitiveIndex)
		{
			ifs >> tmp.m2w;
			sceneObjects.push_back(tmp);
		}
		return sceneObjects;
	}
}
