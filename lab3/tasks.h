#pragma once

#include <numeric>
#include <spdlog/spdlog.h>

#include "Engine/Scene.h"
#include "Labs/3-Rendering/Ray.h"

namespace VCX::Labs::Rendering {

    constexpr float EPS1 = 1e-2f; // distance to prevent self-intersection
    constexpr float EPS2 = 1e-8f; // angle for parallel judgement
    constexpr float EPS3 = 1e-4f; // relative distance to enlarge kdtree

    glm::vec4 GetTexture(Engine::Texture2D<Engine::Formats::RGBA8> const & texture, glm::vec2 const & uvCoord);

    glm::vec4 GetAlbedo(Engine::Material const & material, glm::vec2 const & uvCoord);

    struct Intersection {
        float t, u, v; // ray parameter t, barycentric coordinates (u, v)
    };

    bool IntersectTriangle(Intersection & output, Ray const & ray, glm::vec3 const & p1, glm::vec3 const & p2, glm::vec3 const & p3);

    struct RayHit {
        bool              IntersectState;
        Engine::BlendMode IntersectMode;
        glm::vec3         IntersectPosition;
        glm::vec3         IntersectNormal;
        glm::vec4         IntersectAlbedo;   // [Albedo   (vec3), Alpha     (float)]
        glm::vec4         IntersectMetaSpec; // [Specular (vec3), Shininess (float)]
    };

    struct TrivialRayIntersector {
        Engine::Scene const * InternalScene = nullptr;

        TrivialRayIntersector() = default;

        void InitScene(Engine::Scene const * scene) {
            InternalScene = scene;
        }

        RayHit IntersectRay(Ray const & ray) const {
            RayHit result;
            if (! InternalScene) {
                spdlog::warn("VCX::Labs::Rendering::RayIntersector::IntersectRay(..): uninitialized intersector.");
                result.IntersectState = false;
                return result;
            }
            int          modelIdx, meshIdx;
            Intersection its;
            float        tmin     = 1e7, umin, vmin;
            int          maxmodel = InternalScene->Models.size();
            for (int i = 0; i < maxmodel; ++i) {
                auto const & model  = InternalScene->Models[i];
                int          maxidx = model.Mesh.Indices.size();
                for (int j = 0; j < maxidx; j += 3) {
                    std::uint32_t const * face = model.Mesh.Indices.data() + j;
                    glm::vec3 const &     p1   = model.Mesh.Positions[face[0]];
                    glm::vec3 const &     p2   = model.Mesh.Positions[face[1]];
                    glm::vec3 const &     p3   = model.Mesh.Positions[face[2]];
                    if (! IntersectTriangle(its, ray, p1, p2, p3)) continue;
                    if (its.t < EPS1 || its.t > tmin) continue;
                    tmin = its.t, umin = its.u, vmin = its.v, modelIdx = i, meshIdx = j;
                }
            }
            if (tmin == 1e7) {
                result.IntersectState = false;
                return result;
            }
            auto const &          model     = InternalScene->Models[modelIdx];
            auto const &          normals   = model.Mesh.IsNormalAvailable() ? model.Mesh.Normals : model.Mesh.ComputeNormals();
            auto const &          texcoords = model.Mesh.IsTexCoordAvailable() ? model.Mesh.TexCoords : model.Mesh.GetEmptyTexCoords();
            std::uint32_t const * face      = model.Mesh.Indices.data() + meshIdx;
            glm::vec3 const &     p1        = model.Mesh.Positions[face[0]];
            glm::vec3 const &     p2        = model.Mesh.Positions[face[1]];
            glm::vec3 const &     p3        = model.Mesh.Positions[face[2]];
            glm::vec3 const &     n1        = normals[face[0]];
            glm::vec3 const &     n2        = normals[face[1]];
            glm::vec3 const &     n3        = normals[face[2]];
            glm::vec2 const &     uv1       = texcoords[face[0]];
            glm::vec2 const &     uv2       = texcoords[face[1]];
            glm::vec2 const &     uv3       = texcoords[face[2]];
            result.IntersectState           = true;
            auto const & material           = InternalScene->Materials[model.MaterialIndex];
            result.IntersectMode            = material.Blend;
            result.IntersectPosition        = (1.0f - umin - vmin) * p1 + umin * p2 + vmin * p3;
            result.IntersectNormal          = (1.0f - umin - vmin) * n1 + umin * n2 + vmin * n3;
            glm::vec2 uvCoord               = (1.0f - umin - vmin) * uv1 + umin * uv2 + vmin * uv3;
            result.IntersectAlbedo          = GetAlbedo(material, uvCoord);
            result.IntersectMetaSpec        = GetTexture(material.MetaSpec, uvCoord);

            return result;
        }
    };

    /* Optional: write your own accelerated intersector here */
    struct AABB{
        glm::vec3 Min{ std::numeric_limits<float>::infinity()};
        glm::vec3 Max{ -std::numeric_limits<float>::infinity()};

        void Expand(glm::vec3 const& p){
            Min = glm::min(Min,p);
            Max = glm::max(Max,p);
        }
        void Expand(AABB const& b){
            Min = glm::min(Min,b.Min);
            Max = glm::max(Max,b.Max);
        }
        glm::vec3 Centroid() const{
            return (Min+Max) * 0.5f;
        }
        int LongestAxis() const {
            glm::vec3 ext = Max - Min;
            if (ext.x > ext.y && ext.x > ext.z) return 0;
            if (ext.y > ext.z) return 1;
            return 2;
        }

        bool Intersect(Ray const& ray, float tmin, float tmax) const {
            for (int i = 1; i < 4; i++){
                float origin = (i == 1) ? ray.Origin.x : ( (i == 2) ? ray.Origin.y : ray.Origin.z);
                float dir = (i == 1) ? ray.Direction.x : ((i == 2) ? ray.Direction.y : ray.Direction.z);
                float minRay = (i == 1) ? Min.x : ( i == 2 ? Min.y : Min.z);
                float maxRay = (i == 1) ? Max.x : ( i == 2 ? Max.y : Max.z); 

                if (std::abs(dir) < 1e-9f){
                    if (origin < minRay || origin > maxRay ) return false;
                    else continue;
                }

                float invD = 1.0f / dir;
                float t0 = (minRay - origin) * invD;
                float t1 = (maxRay - origin) * invD;
                if (t0 > t1) std::swap(t0,t1);
                tmin = std::max(tmin,t0);
                tmax = std::min(tmax,t1);
                if (tmin > tmax) return false;
            }
            return true;
        }
    };


    struct MyRayIntersector{
        Engine::Scene const * InternalScene = nullptr;

        struct Prim{
            int modelIdx;
            std::uint32_t faceIdx;
            glm::vec3 centroid;
            AABB bbox;
        };

        struct Node{
            AABB bbox;
            int left = -1; //if not leaf: child indices;
            int right = -1;
            int start = 0; //if leaf: primIndices;
            int count = 0; //共几个
        };

        std::vector<Prim> prims;
        std::vector<int> primIndices;
        std::vector<Node> nodes;

        MyRayIntersector() = default;

        void InitScene(Engine::Scene const * scene){
            InternalScene = scene;
            BuildBVH();
        }

        int build(int start, int count){
            Node node;
            AABB box;
            for (int i = start; i < start + count; ++i){
                box.Expand(prims[primIndices[i]].bbox);
            }
            node.bbox = box;

            int nodeIdx = (int)nodes.size();
            nodes.push_back(node);
            
            if (count <= 8){ //leaf
                nodes[nodeIdx].start = start;
                nodes[nodeIdx].count = count;
                nodes[nodeIdx].left = -1;
                nodes[nodeIdx].right = -1;
                return nodeIdx;
            }

            AABB centroidBB;
            for (int i = start; i < start + count; ++i){
                centroidBB.Expand(prims[primIndices[i]].centroid);
            }
            int axis = centroidBB.LongestAxis();
            int mid = start + count /2;

            std::nth_element(primIndices.begin() + start, primIndices.begin() + mid,
                            primIndices.begin() + start + count,
                            [&](int a, int b){
                                return prims[a].centroid[axis] < prims[b].centroid[axis];
                            });
            int leftChild = build(start,mid-start);
            int rightChild = build(mid, start + count - mid);

            nodes[nodeIdx].start = 0;
            nodes[nodeIdx].count = 0;
            nodes[nodeIdx].left = leftChild;
            nodes[nodeIdx].right = rightChild;

            nodes[nodeIdx].bbox.Min -= glm::vec3(EPS3);
            nodes[nodeIdx].bbox.Max += glm::vec3(EPS3);
            return nodeIdx;
        }

        void BuildBVH(){
            prims.clear();
            primIndices.clear();
            nodes.clear();

            if (!InternalScene) return;
            for (int mi = 0; mi < (int)InternalScene->Models.size(); ++mi) {
                auto const& model = InternalScene->Models[mi];
                auto const& pos   = model.Mesh.Positions;
                auto const& idx   = model.Mesh.Indices;
                for (size_t i = 0; i + 2 < idx.size(); i += 3) {
                    std::uint32_t i0 = idx[i+0];
                    std::uint32_t i1 = idx[i+1];
                    std::uint32_t i2 = idx[i+2];
                    Prim p;
                    p.modelIdx = mi;
                    p.faceIdx = (std::uint32_t)i;
                    glm::vec3 a = pos[i0];
                    glm::vec3 b = pos[i1];
                    glm::vec3 c = pos[i2];
                    p.centroid = (a + b + c) / 3.0f;
                    p.bbox.Expand(a); p.bbox.Expand(b); p.bbox.Expand(c);
                    prims.push_back(p);
                }
            }
            int N = (int)prims.size();
            primIndices.resize(N);
            for (int i = 0; i < N;++i) primIndices[i] = i;

            if (N > 0 ) build(0,N);
        }

        RayHit IntersectRay(Ray const& ray) const{
            RayHit result;
            if (! InternalScene) {
                spdlog::warn("VCX::Labs::Rendering::RayIntersector::IntersectRay(..): uninitialized intersector.");
                result.IntersectState = false;
                return result;
            }
            if (nodes.empty()){
                TrivialRayIntersector t;
                t.InitScene(InternalScene);
                return t.IntersectRay(ray);
            }

            const float INF = 1e10f;
            float bestT = INF;
            int bestPrim = -1;
            float tMin = 0.0f;
            float tMax = INF;

            std::stack<int> stack;
            stack.push(0);

            while(!stack.empty()){
                int nodeIdx = stack.top();
                stack.pop();
                const Node& node = nodes[nodeIdx];
                if (!node.bbox.Intersect(ray, tMin, bestT)) continue;

                if (node.left < 0 && node.right < 0){
                    int start = node.start;
                    int count = node.count;
                    for (int i = start; i < start + count ; ++i){
                        const Prim& p = prims[primIndices[i]];
                        auto const& model = InternalScene->Models[p.modelIdx];
                        auto const& pos = model.Mesh.Positions;
                        auto const& idx = model.Mesh.Indices;
                        std::uint32_t f = p.faceIdx;

                        glm::vec3 v0 = pos[idx[f]];
                        glm::vec3 v1 = pos[idx[f+1]];
                        glm::vec3 v2 = pos[idx[f+2]];

                        Intersection its;
                        if (!IntersectTriangle(its, ray, v0, v1, v2)) continue;
                        if (its.t < EPS1) continue;
                        if (abs(its.t - bestT) < 1e-7f){
                            bestPrim = p.modelIdx > prims[primIndices[bestPrim]].modelIdx ? i : bestPrim;
                        }
                        if (its.t < bestT - 1e-6f){
                            bestT = its.t;
                            bestPrim = i;
                        }
                    }
                }else{
                    if(node.left >= 0) stack.push(node.left);
                    if(node.right >= 0) stack.push(node.right);
                }
            }

            if (bestPrim < 0){
                result.IntersectState = false;
                return result;
            }

            const Prim& p = prims[ primIndices[bestPrim] ];
            auto const& model = InternalScene->Models[p.modelIdx];
            auto const& pos = model.Mesh.Positions;
            auto const& idx = model.Mesh.Indices;
            std::uint32_t f = p.faceIdx;
            glm::vec3 p1 = pos[idx[f]];
            glm::vec3 p2 = pos[idx[f+1]];
            glm::vec3 p3 = pos[idx[f+2]];
            Intersection its;
            IntersectTriangle(its, ray, p1, p2, p3);
            auto const& normals = model.Mesh.IsNormalAvailable() ? model.Mesh.Normals : model.Mesh.ComputeNormals();
            auto const& texcoords = model.Mesh.IsTexCoordAvailable() ? model.Mesh.TexCoords : model.Mesh.GetEmptyTexCoords();

            glm::vec3 const& n1 = normals[idx[f]];
            glm::vec3 const& n2 = normals[idx[f+1]];
            glm::vec3 const& n3 = normals[idx[f+2]];
            glm::vec2 const& uv1 = texcoords[idx[f]];
            glm::vec2 const& uv2 = texcoords[idx[f+1]];
            glm::vec2 const& uv3 = texcoords[idx[f+2]];

            result.IntersectState = true;
            result.IntersectPosition = (1.0f - its.u - its.v) * p1 + its.u * p2 + its.v * p3;
            result.IntersectNormal = (1.0f - its.u - its.v) * n1 + its.u * n2 + its.v * n3;
            glm::vec2 uvCoord = (1.0f - its.u - its.v) * uv1 + its.u * uv2 + its.v * uv3;
            auto const& material = InternalScene->Materials[model.MaterialIndex];
            result.IntersectAlbedo = GetAlbedo(material,uvCoord);
            result.IntersectMetaSpec = GetTexture(material.MetaSpec,uvCoord);

            return result;
        }
    };

    using RayIntersector = MyRayIntersector;

    glm::vec3 RayTrace(const RayIntersector & intersector, Ray ray, int maxDepth, bool enableShadow);

} // namespace VCX::Labs::Rendering
