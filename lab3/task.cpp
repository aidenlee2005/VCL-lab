#include "Labs/3-Rendering/tasks.h"

namespace VCX::Labs::Rendering {

    glm::vec4 GetTexture(Engine::Texture2D<Engine::Formats::RGBA8> const & texture, glm::vec2 const & uvCoord) {
        if (texture.GetSizeX() == 1 || texture.GetSizeY() == 1) return texture.At(0, 0);
        glm::vec2 uv      = glm::fract(uvCoord);
        uv.x              = uv.x * texture.GetSizeX() - .5f;
        uv.y              = uv.y * texture.GetSizeY() - .5f;
        std::size_t xmin  = std::size_t(glm::floor(uv.x) + texture.GetSizeX()) % texture.GetSizeX();
        std::size_t ymin  = std::size_t(glm::floor(uv.y) + texture.GetSizeY()) % texture.GetSizeY();
        std::size_t xmax  = (xmin + 1) % texture.GetSizeX();
        std::size_t ymax  = (ymin + 1) % texture.GetSizeY();
        float       xfrac = glm::fract(uv.x), yfrac = glm::fract(uv.y);
        return glm::mix(glm::mix(texture.At(xmin, ymin), texture.At(xmin, ymax), yfrac), glm::mix(texture.At(xmax, ymin), texture.At(xmax, ymax), yfrac), xfrac);
    }

    glm::vec4 GetAlbedo(Engine::Material const & material, glm::vec2 const & uvCoord) {
        glm::vec4 albedo       = GetTexture(material.Albedo, uvCoord);
        glm::vec3 diffuseColor = albedo;
        return glm::vec4(glm::pow(diffuseColor, glm::vec3(2.2)), albedo.w);
    }

    /******************* 1. Ray-triangle intersection *****************/
    bool IntersectTriangle(Intersection & output, const Ray & ray,
                        const glm::vec3 & p1, const glm::vec3 & p2, const glm::vec3 & p3) {
        const float EPS = 1e-6f;
        glm::vec3 edge1 = p2 - p1;
        glm::vec3 edge2 = p3 - p1;
        glm::vec3 pvec = glm::cross(ray.Direction, edge2);
        float det = glm::dot(edge1, pvec);

        if (fabs(det) < EPS)
            return false;

        float invDet = 1.0f / det;
        glm::vec3 tvec = ray.Origin - p1;

        float u = glm::dot(tvec, pvec) * invDet;
        if (u < 0.0f || u > 1.0f) return false;

        glm::vec3 qvec = glm::cross(tvec, edge1);
        float v = glm::dot(ray.Direction, qvec) * invDet;
        if (v < 0.0f || u + v > 1.0f) return false;

        float t = glm::dot(edge2, qvec) * invDet;
        if (t < EPS) return false; // 交点在光线前方才算有效

        output.t = t;
        output.u = u;
        output.v = v;
        return true;
    }


    glm::vec3 RayTrace(const RayIntersector & intersector, Ray ray, int maxDepth, bool enableShadow) {
        glm::vec3 color(0.0f);
        glm::vec3 weight(1.0f);

        for (int depth = 0; depth < maxDepth; depth++) {
            auto rayHit = intersector.IntersectRay(ray);
            if (! rayHit.IntersectState) return color;
            const glm::vec3 pos       = rayHit.IntersectPosition;
            const glm::vec3 n         = rayHit.IntersectNormal;
            const glm::vec3 kd        = rayHit.IntersectAlbedo;
            const glm::vec3 ks        = rayHit.IntersectMetaSpec;
            const float     alpha     = rayHit.IntersectAlbedo.w;
            const float     shininess = rayHit.IntersectMetaSpec.w * 256;

            glm::vec3 result(0.0f);
            /******************* 2. Whitted-style ray tracing *****************/
            // your code here
            result += intersector.InternalScene->AmbientIntensity * kd;
            for (const Engine::Light & light : intersector.InternalScene->Lights) {
                glm::vec3 l;
                float     attenuation;
                const float bias = 1e-3f;
                /******************* 3. Shadow ray *****************/
                if (light.Type == Engine::LightType::Point) {
                    l           = light.Position - pos;
                    attenuation = 1.0f / glm::dot(l, l);
                    if (enableShadow) {
                        glm::vec3 shadowDir = glm::normalize(l);
                        float maxDist = glm::length(l);
                        Ray shadowRay(pos, shadowDir);
                        auto shadowHit = intersector.IntersectRay(shadowRay);
                        while (shadowHit.IntersectState) {
                            float dist = glm::length(shadowHit.IntersectPosition - pos);
                            if (dist >= maxDist){
                                break;
                            }
                            float alpha = shadowHit.IntersectAlbedo.w;
                            attenuation *= (1.0f - alpha);
                            if (attenuation < 0.01f || alpha >= 0.2) {
                                attenuation = 0;
                                break;
                            }
                            shadowHit = intersector.IntersectRay(Ray(shadowHit.IntersectPosition + shadowDir * 1e-4f, shadowDir)); // next point hit
                        }
                    }
                } else if (light.Type == Engine::LightType::Directional) {
                    l           = light.Direction;
                    attenuation = 1.0f;
                    if (enableShadow) {
                        glm::vec3 shadowDir = glm::normalize(l);
                        auto shadowHit = intersector.IntersectRay(Ray(pos, shadowDir));
                        while (shadowHit.IntersectState) {
                            float alpha = shadowHit.IntersectAlbedo.w;
                            attenuation *= (1.0f - alpha);
                            if (attenuation < 0.01f || alpha >= 0.2) {
                                attenuation = 0;
                                break;
                            }
                            shadowHit = intersector.IntersectRay(Ray(shadowHit.IntersectPosition + shadowDir * 1e-4f, shadowDir)); // next point hit
                        }
                    }
                }

                /******************* 2. Whitted-style ray tracing *****************/
                // your code here
                glm::vec3 L = glm::normalize(l);
                glm::vec3 V = -ray.Direction;
                glm::vec3 R = glm::reflect(-L,n);
                float NdotL = glm::max(glm::dot(n,L),0.0f);
                float RdotV = glm::max(glm::dot(R,V),0.0f);
                glm::vec3 diffuse = kd * NdotL;
                glm::vec3 spec = ks * pow(RdotV, shininess);
                result += attenuation * light.Intensity * (diffuse + spec);

            }

            if (alpha < 0.9) {
                // refraction
                // accumulate color
                glm::vec3 R = alpha * glm::vec3(1.0f);
                color += weight * R * result;
                weight *= glm::vec3(1.0f) - R;

                // generate new ray
                ray = Ray(pos, ray.Direction);
            } else {
                // reflection
                // accumulate color
                glm::vec3 R = ks * glm::vec3(0.5f);
                color += weight * (glm::vec3(1.0f) - R) * result;
                weight *= R;

                // generate new ray
                glm::vec3 out_dir = ray.Direction - glm::vec3(2.0f) * n * glm::dot(n, ray.Direction);
                ray               = Ray(pos, out_dir);
            }
        }

        return color;
    }
} // namespace VCX::Labs::Rendering
