#include "IO.h"

namespace util
{

void trimString(std::string & str)
{
    size_t start = str.find_first_not_of(" \t\r\n");
    size_t end = str.find_last_not_of(" \t\r\n");

    if ((std::string::npos == start) || (std::string::npos == end))
        str = "";
    else
        str = str.substr(start, end - start + 1);
}

bool readFromBinaryStl(const char* filename, QList<GeomTriangle>& triangles)
{
    ifstream file;
    file.open(filename, ios::binary | ios::in);
    if (file.is_open()) {

        unsigned int numberOfTriangles = 0;
        file.ignore(80);
        file.read((char *)&numberOfTriangles, sizeof(int));

        triangles.clear();
        triangles.reserve(numberOfTriangles);
        while (numberOfTriangles--) {
            GeomTriangle triangle;
            file.read((char *)&(triangle.normal[0]), sizeof(float));
            file.read((char *)&(triangle.normal[1]), sizeof(float));
            file.read((char *)&(triangle.normal[2]), sizeof(float));
            //file.ignore(12);
            for (size_t i = 0; i < 3; i++) {
                file.read((char *)&(triangle.vertex[i][0]), sizeof(float));
                file.read((char *)&(triangle.vertex[i][1]), sizeof(float));
                file.read((char *)&(triangle.vertex[i][2]), sizeof(float));
            }
            file.ignore(2);
            //QVector3D side1 = triangle._vertex[1] - triangle._vertex[0];
            //QVector3D side2 = triangle._vertex[2] - triangle._vertex[0];
            //triangle._normal = QVector3D::normal(side1, side2);

            triangles.push_back(triangle);
        }
        file.close();
        return true;
    }
    return false;
}

bool saveToBinaryStl(QList<GeomTriangle>& triangles, const char* filename)
{
    if (triangles.empty()) return false;
    ofstream file;
    file.open(filename, ios::binary | ios::out);
    if (file.is_open()) {
        const char header[80] =
            "binary stl file"
            "                                                                ";
        file.write(header, 80);

        auto faces = triangles.size();
        file.write(reinterpret_cast<char*>(&faces), sizeof(int));

        std::vector<int> vIndices;

        for (auto& t : triangles) {
            short attr = 0;
            file.write(reinterpret_cast<char*>(&(t.normal)), sizeof(QVector3D));
            file.write(reinterpret_cast<char*>(&(t.vertex[0])), sizeof(QVector3D));
            file.write(reinterpret_cast<char*>(&(t.vertex[1])), sizeof(QVector3D));
            file.write(reinterpret_cast<char*>(&(t.vertex[2])), sizeof(QVector3D));
            file.write(reinterpret_cast<char*>(&attr), sizeof(short));
        }
        file.close();
        return true;
    }
    return false;
}

bool readFromObj(const char * filename, QList<GeomTriangle>& triangles)
{
    ifstream file;
    file.open(filename, ios::in);
    if (file.is_open()) {
 
        vector<QVector3D> vertices;
        vector<int> indices;

        string line, key;
        int maxIndex = std::numeric_limits<int>().min();
        while (!file.eof()) {
            getline(file, line);
            if (file.bad()) return false;
            trimString(line);

            if (0 == line.size() || '#' == line[0] || isspace(line[0])) continue;
            istringstream iss(line);
            iss >> key;
            
            if ("v" == key) {
                QVector3D v;
                iss >> v[0]; iss >> v[1]; iss >> v[2];
                if (!iss.fail()) vertices.push_back(v);
            }

            if ("f" == key) {
                while (!iss.eof()) {
                    int index;
                    /// block: vertex/texCoord/normal
                    string block; iss >> block;
                    size_t found = block.find("/");

                    auto tmp = (found != std::string::npos) ? 
                        istringstream(block.substr(0, found)) : istringstream(block);
                    tmp >> index; index--;
                    indices.push_back(index);

                    maxIndex = index > maxIndex ? index : maxIndex;
                }
            }
        }

        triangles.clear();
        if (!vertices.empty() && !indices.empty() && maxIndex < vertices.size()) {

            for (int f = 0; f < indices.size(); f+=3) {
                GeomTriangle triangle;
                for (int v = 0; v < 3; ++v) {
                    auto& index = indices[f+v];
                    if (index >= vertices.size()) return false;
                    triangle.vertex[v] = vertices[index];
                }
                triangle.normal = QVector3D::normal(triangle.vertex[1] - triangle.vertex[0],
                                                     triangle.vertex[2] - triangle.vertex[1]);
                triangles.push_back(triangle);
            }
        }

        file.close();
        return true;
    }
    return false;
}

bool saveToObj(QList<GeomTriangle>& triangles, const char * filename)
{
    if (triangles.empty()) return false;
    ofstream file;
    file.open(filename, ios::out);
    if (file.is_open()) {

        file.precision(6);
        file << std::fixed;

        vector<QVector3D> vertices;
        vector<QVector3D> normals;
        vector<int> vertIds;
        map<QVector3D, int, VertexLess> vmap;
        for (auto& triangle : triangles) {
            for (auto& v : triangle.vertex) {
                auto ret = vmap.emplace(v, -1);
                if (ret.second) {
                    vertices.push_back(v);
                    normals.push_back(triangle.normal);
                    ret.first->second = vertices.size(); 
                }
                vertIds.push_back(ret.first->second);
                normals[ret.first->second - 1] += triangle.normal;
            }
        }
        vmap.clear();

        // header
        file << "# " << vertices.size() << " vertices, ";
        file << vertIds.size() / 3 << " faces" << '\n';

        // vertex
        for (size_t i = 0, vn = vertices.size(); i < vn; ++i) {
            auto& v = vertices[i];
            ///auto n = normals[i].normalized();

            file << "v " << v[0] << " " << v[1] << " " << v[2] << '\n';
            ///file << "vn " << n[0] << " " << n[1] << " " << n[2] << '\n';
        }
        // faces
        for (size_t i = 0, ni = vertIds.size(); i < ni - 2; i += 3) {
            /// only vertices
            file << "f " << vertIds[i] << " " << vertIds[i + 1] << " " << vertIds[i + 2] << "\n";
        }

        file << "# end of file, soonsolid";

        file.close();
        return true;
    }
    return false;
}

}
