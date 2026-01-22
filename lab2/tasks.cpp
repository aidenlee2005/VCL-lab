#include <unordered_map>
#include <unordered_set>

#include <glm/gtc/matrix_inverse.hpp>
#include <spdlog/spdlog.h>

#include "Labs/2-GeometryProcessing/DCEL.hpp"
#include "Labs/2-GeometryProcessing/tasks.h"

namespace VCX::Labs::GeometryProcessing {

#include "Labs/2-GeometryProcessing/marching_cubes_table.h"

    /******************* 1. Mesh Subdivision *****************/
    void SubdivisionMesh(Engine::SurfaceMesh const & input, Engine::SurfaceMesh & output, std::uint32_t numIterations) {
        Engine::SurfaceMesh curr_mesh = input;
        // We do subdivison iteratively.
        for (std::uint32_t it = 0; it < numIterations; ++it) {
            // During each iteration, we first move curr_mesh into prev_mesh.
            Engine::SurfaceMesh prev_mesh;
            prev_mesh.Swap(curr_mesh);
            // Then we create doubly connected edge list.
            DCEL G(prev_mesh);
            if (! G.IsManifold()) {
                spdlog::warn("VCX::Labs::GeometryProcessing::SubdivisionMesh(..): Non-manifold mesh.");
                return;
            }
            // Note that here curr_mesh has already been empty.
            // We reserve memory first for efficiency.
            curr_mesh.Positions.reserve(prev_mesh.Positions.size() * 3 / 2);
            curr_mesh.Indices.reserve(prev_mesh.Indices.size() * 4);
            // Then we iteratively update currently existing vertices.
            for (std::size_t i = 0; i < prev_mesh.Positions.size(); ++i) {
                // Update the currently existing vertex v from prev_mesh.Positions.
                // Then add the updated vertex into curr_mesh.Positions.
                auto v           = G.Vertex(i);
                auto neighbors   = v->Neighbors();
                // your code here:
                int n = neighbors.size();
                float u;
                if (n == 3){
                    u = float(3.0/16);
                }
                else{
                    u = float(3.0/(8*n));
                }
                glm::vec3 sum {0.0f};
                for (auto i: neighbors){
                    sum += prev_mesh.Positions[i];
                }
                glm::vec3 newPos = (1 - n*u) * prev_mesh.Positions[i] + u * sum;
                curr_mesh.Positions.emplace_back(newPos);
            }
            // We create an array to store indices of the newly generated vertices.
            // Note: newIndices[i][j] is the index of vertex generated on the "opposite edge" of j-th
            //       vertex in the i-th triangle.
            std::vector<std::array<std::uint32_t, 3U>> newIndices(prev_mesh.Indices.size() / 3, { ~0U, ~0U, ~0U });
            // Iteratively process each halfedge.
            for (auto e : G.Edges()) {
                // newIndices[face index][vertex index] = index of the newly generated vertex
                newIndices[G.IndexOf(e->Face())][e->EdgeLabel()] = curr_mesh.Positions.size();
                auto eTwin                                       = e->TwinEdgeOr(nullptr);
                // eTwin stores the twin halfedge.
                if (! eTwin) {
                    // When there is no twin halfedge (so, e is a boundary edge):
                    // your code here: generate the new vertex and add it into curr_mesh.Positions.
                    glm::vec3 newPos = 0.5f * (prev_mesh.Positions[e->From()] + prev_mesh.Positions[e->To()]);
                    curr_mesh.Positions.emplace_back(newPos);
                } else {
                    // When the twin halfedge exists, we should also record:
                    //     newIndices[face index][vertex index] = index of the newly generated vertex
                    // Because G.Edges() will only traverse once for two halfedges,
                    //     we have to record twice.
                    newIndices[G.IndexOf(eTwin->Face())][e->TwinEdge()->EdgeLabel()] = curr_mesh.Positions.size();
                    // your code here: generate the new vertex and add it into curr_mesh.Positions.
                    glm::vec3 newPos = 0.125f * (prev_mesh.Positions[e->OppositeVertex()] + prev_mesh.Positions[e->TwinOppositeVertex()]) 
                                    + 0.375f * (prev_mesh.Positions[e->From()] + prev_mesh.Positions[e->To()]);
                    curr_mesh.Positions.emplace_back(newPos);
                }
            }

            // Here we've already build all the vertices.
            // Next, it's time to reconstruct face indices.
            for (std::size_t i = 0; i < prev_mesh.Indices.size(); i += 3U) {
                // For each face F in prev_mesh, we should create 4 sub-faces.
                // v0,v1,v2 are indices of vertices in F.
                // m0,m1,m2 are generated vertices on the edges of F.
                auto v0           = prev_mesh.Indices[i + 0U];
                auto v1           = prev_mesh.Indices[i + 1U];
                auto v2           = prev_mesh.Indices[i + 2U];
                auto [m0, m1, m2] = newIndices[i / 3U];
                // Note: m0 is on the opposite edge (v1-v2) to v0.
                // Please keep the correct indices order (consistent with order v0-v1-v2)
                //     when inserting new face indices.
                // toInsert[i][j] stores the j-th vertex index of the i-th sub-face.
                std::uint32_t toInsert[4][3] = {
                    // your code here:
                    {v0, m2, m1},
                    {m2, v1, m0},
                    {m1, m0, v2},
                    {m0, m1, m2}
                };
                // Do insertion.
                curr_mesh.Indices.insert(
                    curr_mesh.Indices.end(),
                    reinterpret_cast<std::uint32_t *>(toInsert),
                    reinterpret_cast<std::uint32_t *>(toInsert) + 12U
                );
            }

            if (curr_mesh.Positions.size() == 0) {
                spdlog::warn("VCX::Labs::GeometryProcessing::SubdivisionMesh(..): Empty mesh.");
                output = input;
                return;
            }
        }
        // Update output.
        output.Swap(curr_mesh);
    }

    /******************* 2. Mesh Parameterization *****************/
    void Parameterization(Engine::SurfaceMesh const & input, Engine::SurfaceMesh & output, const std::uint32_t numIterations) {
        // Copy.
        output = input;
        // Reset output.TexCoords.
        output.TexCoords.resize(input.Positions.size(), glm::vec2 { 0 });

        // Build DCEL.
        DCEL G(input);
        if (! G.IsManifold()) {
            spdlog::warn("VCX::Labs::GeometryProcessing::Parameterization(..): non-manifold mesh.");
            return;
        }

        // Set boundary UVs for boundary vertices.
        // your code here: directly edit output.TexCoords
        std::vector<int> boundaryOrdered;
        int startidx = -1;
        for(int i = 0; i< input.Positions.size();++i){
            auto v = G.Vertex(i);
            if(v && v->OnBoundary()){
                startidx = i;
                break;
            }
        }
        auto v = G.Vertex(startidx);
        auto e = reinterpret_cast<const VCX::Labs::GeometryProcessing::DCEL::HalfEdge*>(v);
        while(e->TwinEdgeOr(nullptr)){
            e = e->TwinEdgeOr(nullptr)->NextEdge();
        }
        auto startedge = e;
        do{
            boundaryOrdered.push_back(e->From());
            e = e->NextEdge();
            while(e->TwinEdgeOr(nullptr)){
                e = e->TwinEdgeOr(nullptr)->NextEdge();
            }
        } while(e!= startedge);

        int boundarySize = boundaryOrdered.size();
        for (int i = 0; i < boundarySize; ++i){
            int idx = boundaryOrdered[i];
            float angle = 2.0f * 3.1415926f * i / boundarySize;
            output.TexCoords[idx] = glm::vec2(0.5f + 0.5f * cos(angle), 0.5f + 0.5f * sin(angle));
        }
        int n = input.Positions.size();
        // Solve equation via Gauss-Seidel Iterative Method.
        for (int k = 0; k < numIterations; ++k) {
            // your code here:
            for (int i = 0; i < n; ++i){
                if (G.Vertex(i) && G.Vertex(i)->OnBoundary()) continue;
                auto v = G.Vertex(i);
                auto neighbors = v->Neighbors();
                int d = neighbors.size();
                glm::vec2 sum {0.0f};
                for (int j = 0; j < d; ++j){
                    sum += (1.0f/d) * output.TexCoords[neighbors[j]];
                }
                output.TexCoords[i] = sum;
            }
        }
    }

    /******************* 3. Mesh Simplification *****************/

    void SimplifyMesh(Engine::SurfaceMesh const & input, Engine::SurfaceMesh & output, float simplification_ratio) {

        DCEL G(input);
        if (! G.IsManifold()) {
            spdlog::warn("VCX::Labs::GeometryProcessing::SimplifyMesh(..): Non-manifold mesh.");
            return;
        }
        // We only allow watertight mesh.
        if (! G.IsWatertight()) {
            spdlog::warn("VCX::Labs::GeometryProcessing::SimplifyMesh(..): Non-watertight mesh.");
            return;
        }

        // Copy.
        output = input;

        // Compute Kp matrix of the face f.
        auto UpdateQ {
            [&G, &output] (DCEL::Triangle const * f) -> glm::mat4 {
                // your code here:
                auto v0 = output.Positions[f->VertexIndex(0)];
                auto v1 = output.Positions[f->VertexIndex(1)];
                auto v2 = output.Positions[f->VertexIndex(2)];
                auto normal = glm::normalize(glm::cross(v1 - v0, v2 - v0));
                float d = -glm::dot(normal, v0);
                glm::vec4 p(normal, d);
                return glm::outerProduct(p, p);
            }
        };

        // The struct to record contraction info.
        struct ContractionPair {
            DCEL::HalfEdge const * edge;            // which edge to contract; if $edge == nullptr$, it means this pair is no longer valid
            glm::vec4              targetPosition;  // the targetPosition $v$ for vertex $edge->From()$ to move to
            float                  cost;            // the cost $v.T * Qbar * v$
        };

        // Given an edge (v1->v2), the positions of its two endpoints (p1, p2) and the Q matrix (Q1+Q2),
        //     return the ContractionPair struct.
        static constexpr auto MakePair {
            [] (DCEL::HalfEdge const * edge,
                glm::vec3 const & p1,
                glm::vec3 const & p2,
                glm::mat4 const & Q
            ) -> ContractionPair {
                glm::vec4 v;
                glm::mat3 Q3(Q);
                if (abs(glm::determinant(Q3)) < 1e-3f) {
                    v = glm::vec4((p1 + p2) * 0.5f, 1.0f);
                } else {
                    glm::vec3 q(Q[0][3], Q[1][3], Q[2][3]);
                    glm::vec3 t = -glm::inverse(Q3) * q;
                    v = glm::vec4(t, 1.0f);
                }
                float cost = glm::dot(v, Q * v);
                return {edge, v, cost};

            }
        };

        // pair_map: map EdgeIdx to index of $pairs$
        // pairs:    store ContractionPair
        // Qv:       $Qv[idx]$ is the Q matrix of vertex with index $idx$
        // Kf:       $Kf[idx]$ is the Kp matrix of face with index $idx$
        std::unordered_map<DCEL::EdgeIdx, std::size_t> pair_map; 
        std::vector<ContractionPair>                   pairs; 
        std::vector<glm::mat4>                         Qv(G.NumOfVertices(), glm::mat4(0));
        std::vector<glm::mat4>                         Kf(G.NumOfFaces(),    glm::mat4(0));

        // Initially, we compute Q matrix for each faces and it accumulates at each vertex.
        for (auto f : G.Faces()) {
            auto Q                 = UpdateQ(f);
            Qv[f->VertexIndex(0)] += Q;
            Qv[f->VertexIndex(1)] += Q;
            Qv[f->VertexIndex(2)] += Q;
            Kf[G.IndexOf(f)]       = Q;
        }

        pair_map.reserve(G.NumOfFaces() * 3);
        pairs.reserve(G.NumOfFaces() * 3 / 2);

        // Initially, we make pairs from all the contractable edges.
        for (auto e : G.Edges()) {
            if (! G.IsContractable(e)) continue;
            auto v1                            = e->From();
            auto v2                            = e->To();
            auto pair                          = MakePair(e, input.Positions[v1], input.Positions[v2], Qv[v1] + Qv[v2]);
            pair_map[G.IndexOf(e)]             = pairs.size();
            pair_map[G.IndexOf(e->TwinEdge())] = pairs.size();
            pairs.emplace_back(pair);
        }

        // Loop until the number of vertices is less than $simplification_ratio * initial_size$.
        while (G.NumOfVertices() > simplification_ratio * Qv.size()) {
            // Find the contractable pair with minimal cost.
            std::size_t min_idx = ~0;
            for (std::size_t i = 1; i < pairs.size(); ++i) {
                if (! pairs[i].edge) continue;
                if (!~min_idx || pairs[i].cost < pairs[min_idx].cost) {
                    if (G.IsContractable(pairs[i].edge)) min_idx = i;
                    else pairs[i].edge = nullptr;
                }
            }
            if (!~min_idx) break;

            // top:    the contractable pair with minimal cost
            // v1:     the reserved vertex
            // v2:     the removed vertex
            // result: the contract result
            // ring:   the edge ring of vertex v1
            ContractionPair &  top    = pairs[min_idx];
            auto               v1     = top.edge->From();
            auto               v2     = top.edge->To();
            auto               result = G.Contract(top.edge);
            auto               ring   = G.Vertex(v1)->Ring();

            top.edge             = nullptr;            // The contraction has already been done, so the pair is no longer valid. Mark it as invalid.
            output.Positions[v1] = top.targetPosition; // Update the positions.

            // We do something to repair $pair_map$ and $pairs$ because some edges and vertices no longer exist.
            for (int i = 0; i < 2; ++i) {
                DCEL::EdgeIdx removed           = G.IndexOf(result.removed_edges[i].first);
                DCEL::EdgeIdx collapsed         = G.IndexOf(result.collapsed_edges[i].second);
                pairs[pair_map[removed]].edge   = result.collapsed_edges[i].first;
                pairs[pair_map[collapsed]].edge = nullptr;
                pair_map[collapsed]             = pair_map[G.IndexOf(result.collapsed_edges[i].first)];
            }

            // For the two wing vertices, each of them lose one incident face.
            // So, we update the Q matrix.
            Qv[result.removed_faces[0].first] -= Kf[G.IndexOf(result.removed_faces[0].second)];
            Qv[result.removed_faces[1].first] -= Kf[G.IndexOf(result.removed_faces[1].second)];

            // For the vertex v1, Q matrix should be recomputed.
            // And as the position of v1 changed, all the vertices which are on the ring of v1 should update their Q matrix as well.
            Qv[v1] = glm::mat4(0);
            for (auto e : ring) {
                // your code here:
                //     1. Compute the new Kp matrix for $e->Face()$.
                //     2. According to the difference between the old Kp (in $Kf$) and the new Kp (computed in step 1),
                //        update Q matrix of each vertex on the ring (update $Qv$).
                //     3. Update Q matrix of vertex v1 as well (update $Qv$).
                //     4. Update $Kf$.
                auto newKp = UpdateQ(e->Face());
                auto oldKp = Kf[G.IndexOf(e->Face())];
                auto deltaKp = newKp - oldKp;
                Qv[e->From()] += deltaKp;
                Qv[e->To()] += deltaKp;
                // for(int i = 0; i < 3; i++){
                //     auto v = f->VertexIndex(i);
                //     Qv[v] += - oldKp + newKp;
                // }
                Qv[v1] += newKp;
                Kf[G.IndexOf(e->Face())] = newKp;
            }

            // Finally, as the Q matrix changed, we should update the relative ContractionPair in pairs.
            // Any pair with the Q matrix of its endpoints changed, should be remade by MakePair.
            
            auto neighbors = G.Vertex(v1)->Neighbors();
            for (auto v : neighbors) {
                for (auto f : G.Vertex(v)->Faces()) {
                    for (int i = 0; i < 3; ++i) {
                        auto e = f->Edge(i);
                        auto p1_index = e->From();
                        auto p2_index = e->To();
                        auto p1 = output.Positions[p1_index];
                        auto p2 = output.Positions[p2_index];
                        auto Q = Qv[p1_index] + Qv[p2_index];
                        pairs[pair_map[G.IndexOf(e)]] = MakePair(e, p1, p2, Q);
                    }
                }
            }
        }

        // In the end, we check if the result mesh is watertight and manifold.
        if (! G.DebugWatertightManifold()) {
            spdlog::warn("VCX::Labs::GeometryProcessing::SimplifyMesh(..): Result is not watertight manifold.");
        }

        auto exported = G.ExportMesh();
        output.Indices.swap(exported.Indices);
    }

    /******************* 4. Mesh Smoothing *****************/
    void SmoothMesh(Engine::SurfaceMesh const & input, Engine::SurfaceMesh & output, std::uint32_t numIterations, float lambda, bool useUniformWeight) {
        // Define function to compute cotangent value of the angle v1-vAngle-v2
        static constexpr auto GetCotangent {
            [] (glm::vec3 vAngle, glm::vec3 v1, glm::vec3 v2) -> float {
                // your code here:
                if (glm::length(v1 - vAngle) < 1e-6 || glm::length(v2 - vAngle) < 1e-6) 
                    return 0.0f;
                glm::vec3 a = glm::normalize(v1 - vAngle);
                glm::vec3 b = glm::normalize(v2 - vAngle);
                float cosAngle = glm::dot(a, b);
                float sinAngle = glm::length(glm::cross(a, b));
                if (abs(sinAngle) < 1e-6f) return 0.0f;
                float cot = glm::clamp(cosAngle / sinAngle, -1e6f, 1e6f);
                if (cot < 0){
                    return -cot;
                }
                return cot;
                }
        };

        DCEL G(input);
        if (! G.IsManifold()) {
            spdlog::warn("VCX::Labs::GeometryProcessing::SmoothMesh(..): Non-manifold mesh.");
            return;
        }
        // We only allow watertight mesh.
        if (! G.IsWatertight()) {
            spdlog::warn("VCX::Labs::GeometryProcessing::SmoothMesh(..): Non-watertight mesh.");
            return;
        }

        Engine::SurfaceMesh prev_mesh;
        prev_mesh.Positions = input.Positions;
        for (std::uint32_t iter = 0; iter < numIterations; ++iter) {
            Engine::SurfaceMesh curr_mesh = prev_mesh;
            for (std::size_t i = 0; i < input.Positions.size(); ++i) {
                // your code here: curr_mesh.Positions[i] = ...
                if (useUniformWeight){
                    auto v = G.Vertex(i);
                    auto neighbors = v->Neighbors();
                    int d = neighbors.size();
                    glm::vec3 sum {0.0f};
                    for (auto i: neighbors){
                        sum += prev_mesh.Positions[i];
                    }
                    curr_mesh.Positions[i] = sum / float(d);
                }
                else{
                    auto v = G.Vertex(i);
                    auto ring = v->Ring();
                    glm::vec3 sum {0.0f};
                    float total_weight = 0.0f;
                    for (auto e: ring){
                        auto v2 = e->From();
                        auto v3 = e->To();
                        auto v4 = e->PrevEdge()->From();
                        auto neighbor = prev_mesh.Positions[v2];
                        auto vertexalpha = prev_mesh.Positions[v3];
                        auto vertexbeta = prev_mesh.Positions[v4];
                        float cot1 = GetCotangent(prev_mesh.Positions[i], vertexalpha, neighbor);
                        float cot2 = GetCotangent(prev_mesh.Positions[i], vertexbeta, neighbor);
                        auto weight = cot1 + cot2;
                        sum += weight * neighbor;  
                        total_weight += weight;                  
                    }
                    if (abs(total_weight) < 1e-6f) 
                        curr_mesh.Positions[i] = prev_mesh.Positions[i];
                    else
                        curr_mesh.Positions[i] = (1-lambda) * prev_mesh.Positions[i] + lambda * (sum / total_weight);
                }
            }
            // Move curr_mesh to prev_mesh.
            prev_mesh.Swap(curr_mesh);
        }
        // Move prev_mesh to output.
        output.Swap(prev_mesh);
        // Copy indices from input.
        output.Indices = input.Indices;
    }

    /******************* 5. Marching Cubes *****************/
    void MarchingCubes(Engine::SurfaceMesh & output, const std::function<float(const glm::vec3 &)> & sdf, const glm::vec3 & grid_min, const float dx, const int n) {
        // your code here:
        auto getBi = [&](glm::vec3& grid) -> int {
            int code = 0;
            for (int i = 0; i < 8; ++i){
                glm::vec3  tmp = grid + glm::vec3((i & 1) * dx, ((i >> 1) & 1) * dx, (i >> 2) * dx);
                if(sdf(tmp) > 0) code |= (1 << i);
            }
            return code;
        };

        auto unit = [&](int idx) -> glm::vec3 {
            if (idx == 0) return glm::vec3(1, 0, 0);
            if (idx == 1) return glm::vec3(0, 1, 0);
            if (idx == 2) return glm::vec3(0, 0, 1);
            return glm::vec3(0, 0, 0);
        };
        
        for (int x = 0 ; x < n; x++){
            for (int y = 0; y < n; y++){
                for (int z = 0;z < n; z++){

                    glm::vec3 grid = grid_min + glm::vec3(x, y, z) * dx;
                    int v = getBi(grid);
                    int edgeidx = c_EdgeStateTable[v];
                    int edge_vertex_idx[12];
                    for (int e = 0; e < 12; e++){
                        if ((edgeidx >> e) & 1){
                            glm::vec3 p1 = grid + dx * (e & 1) * unit(((e >> 2) + 1) % 3) + dx * ((e >> 1) & 1) * unit(((e >> 2) + 2) % 3);
                            glm::vec3 p2 = p1 + dx * unit(e >> 2);
                            float valp1 = sdf(p1);
                            float valp2 = sdf(p2);
                            glm::vec3 newp = (valp2 - 0) / (valp2 - valp1) * p1 + (0 - valp1) / (valp2 - valp1) * p2;
                            edge_vertex_idx[e] = output.Positions.size();
                            output.Positions.push_back(newp);
                        }
                    }

                    auto triidx =c_EdgeOrdsTable[v];
                    int l = triidx.size() / 3;
                    for (int i = 0; i < l; i++){
                        int e0 = triidx[3*i];
                        int e1 = triidx[3*i + 1];
                        int e2 = triidx[3*i + 2];
                        if (e0 == -1 || e1 == -1 || e2 == -1) break;
                        output.Indices.push_back(edge_vertex_idx[e0]);
                        output.Indices.push_back(edge_vertex_idx[e2]);
                        output.Indices.push_back(edge_vertex_idx[e1]);
                    }
                }
            }
        }

    }
} // namespace VCX::Labs::GeometryProcessing

