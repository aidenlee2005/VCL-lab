#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <spdlog/spdlog.h>
#include <iostream>
#include "Labs/4-Animation/tasks.h"
#include "IKSystem.h"
#include "CustomFunc.inl"


namespace VCX::Labs::Animation {
    void ForwardKinematics(IKSystem & ik, int StartIndex) {
        if (StartIndex == 0) {
            ik.JointGlobalRotation[0] = ik.JointLocalRotation[0];
            ik.JointGlobalPosition[0] = ik.JointLocalOffset[0];
            StartIndex                = 1;
        }
        
        for (int i = StartIndex; i < ik.JointLocalOffset.size(); i++) {
            // your code here: forward kinematics, update JointGlobalPosition and JointGlobalRotation
            glm::quat parentRot = ik.JointGlobalRotation[i-1];
            ik.JointGlobalRotation[i] = parentRot * ik.JointLocalRotation[i];
            glm::vec3 rotatedOffset = parentRot * ik.JointLocalOffset[i];
            ik.JointGlobalPosition[i] = rotatedOffset + ik.JointGlobalPosition[i-1];
        }
    }

    void InverseKinematicsCCD(IKSystem & ik, const glm::vec3 & EndPosition, int maxCCDIKIteration, float eps) {
        ForwardKinematics(ik, 0);
        // These functions will be useful: glm::normalize, glm::rotation, glm::quat * glm::quat
        int N = ik.JointLocalOffset.size();
        for (int CCDIKIteration = 0; CCDIKIteration < maxCCDIKIteration && glm::l2Norm(ik.EndEffectorPosition() - EndPosition) > eps; CCDIKIteration++) {
            // your code here: ccd ik
            for (int i = N-2; i >= 0; i--){
                glm::vec3 jointPos = ik.JointGlobalPosition[i];
                glm::vec3 effPos = ik.JointGlobalPosition[N-1];
                glm::vec3 current = glm::normalize(effPos - jointPos);
                glm::vec3 expect = glm::normalize(EndPosition - jointPos);
                
                glm::quat rot = glm::rotation(current, expect);
                ik.JointLocalRotation[i] = rot * ik.JointLocalRotation[i];
                ForwardKinematics(ik, i);
            }
        }
    }

    void InverseKinematicsFABR(IKSystem & ik, const glm::vec3 & EndPosition, int maxFABRIKIteration, float eps) {
        ForwardKinematics(ik, 0);
        int nJoints = ik.NumJoints();
        std::vector<glm::vec3> backward_positions(nJoints, glm::vec3(0, 0, 0)), forward_positions(nJoints, glm::vec3(0, 0, 0));
        for (int IKIteration = 0; IKIteration < maxFABRIKIteration && glm::l2Norm(ik.EndEffectorPosition() - EndPosition) > eps; IKIteration++) {
            // task: fabr ik
            // backward update
            backward_positions = ik.JointGlobalPosition;
            forward_positions = ik.JointGlobalPosition;
            backward_positions[nJoints - 1] = EndPosition;
            for (int i = nJoints - 2; i >= 0; i--) {
                // your code here
                glm::vec3 dir = glm::normalize(backward_positions[i] - backward_positions[i+1]);
                backward_positions[i] = backward_positions[i+1] + dir * ik.JointOffsetLength[i+1];
            }

            // forward update
            forward_positions[0] = ik.JointGlobalPosition[0];
            backward_positions[0] = forward_positions[0];
            for (int i = 0; i < nJoints - 1; i++) {
                // your code here
                glm::vec3 dir = glm::normalize(backward_positions[i+1] - backward_positions[i]);
                forward_positions[i+1] = forward_positions[i] + dir * ik.JointOffsetLength[i+1];
            }
            ik.JointGlobalPosition = forward_positions; // copy forward positions to joint_positions
        }

        // Compute joint rotation by position here.
        for (int i = 0; i < nJoints - 1; i++) {
            ik.JointGlobalRotation[i] = glm::rotation(glm::normalize(ik.JointLocalOffset[i + 1]), glm::normalize(ik.JointGlobalPosition[i + 1] - ik.JointGlobalPosition[i]));
        }
        ik.JointLocalRotation[0] = ik.JointGlobalRotation[0];
        for (int i = 1; i < nJoints - 1; i++) {
            ik.JointLocalRotation[i] = glm::inverse(ik.JointGlobalRotation[i - 1]) * ik.JointGlobalRotation[i];
        }
        ForwardKinematics(ik, 0);
    }

    IKSystem::Vec3ArrPtr IKSystem::BuildCustomTargetPosition() {
        bool useEinstein = true;
        using Vec3Arr = std::vector<glm::vec3>;
        if (useEinstein){
            // 原始参数范围
            float T0 = 0.0f;
            float T1 = 92.0f * glm::pi<float>();
            int   denseSamples = 20000;          // 初次高密采样
            float scale = 1.5e-3f;
            float minKeepDist = 1e-5f;           // 去除极近重复点
            int   targetCount = 1800;
            // 1. 高密采样
            std::vector<glm::vec3> raw;
            raw.reserve(denseSamples);
            glm::vec3 last(1e9f);
            for(int i=0;i<=denseSamples;i++){
                float t = T0 + (T1 - T0) * (float(i)/denseSamples);
                float x_val = scale * custom_x(t);
                float y_val = scale * custom_y(t);
                if (std::abs(x_val) < 1e-3f || std::abs(y_val) < 1e-3f) {
                    last = glm::vec3(1e9f); // 重置，避免与前一个合并
                    continue;
                }
                glm::vec3 p = {1.6f - x_val, 0.0f, y_val - 0.2f};
                if (last.x < 1e8f && glm::length(p - last) < minKeepDist) continue;
                raw.push_back(p);
                last = p;
            }
            if (raw.size() < 2) {
                auto out = std::make_shared<Vec3Arr>();
                return out;
            }
            // 2. 累积弧长
            std::vector<float> acc(raw.size(),0.f);
            for(size_t i=1;i<raw.size();++i){
                acc[i] = acc[i-1] + glm::length(raw[i]-raw[i-1]);
            }
            float totalLen = acc.back();
            if (totalLen <= 0.f){
                auto out = std::make_shared<Vec3Arr>();
                return out;
            }
            // 3. 均匀重采样
            auto uniform = std::make_shared<Vec3Arr>();
            uniform->reserve(targetCount);
            float step = totalLen / (targetCount - 1);
            size_t cursor = 0;
            for(int k=0;k<targetCount;k++){
                float need = step * k;
                // 前推进到 acc[cursor] <= need <= acc[cursor+1]
                while(cursor + 1 < acc.size() && acc[cursor+1] < need) cursor++;
                if (cursor + 1 >= acc.size()){
                    uniform->push_back(raw.back());
                    continue;
                }
                float a = acc[cursor];
                float b = acc[cursor+1];
                if (b-a >= 2e-2f){
                    uniform->push_back(raw[cursor+1]);
                }else{
                    float alpha = (need - a) / (b - a + 1e-12f);
                    glm::vec3 p = raw[cursor] * (1.f - alpha) + raw[cursor+1] * alpha;
                    uniform->push_back(p);
                }
            }
            return uniform;
        }

        // LSH love LHQ 
        using Vec3Arr = std::vector<glm::vec3>;
        auto pts = std::make_shared<Vec3Arr>();

        auto seg = [&](glm::vec3 a, glm::vec3 b, int n){
            for(int i=0;i<=n;i++){
                float t=float(i)/n;
                pts->push_back(a*(1.f-t)+b*t);
            }
        };
        auto poly = [&](std::vector<glm::vec3> const& v,int per){
            for(size_t i=0;i+1<v.size();++i) seg(v[i],v[i+1],per);
        };

        // 参数
        float h = 1.0f;
        float w = 0.5f;
        float gap = 0.45f;
        float gapHeart = 0.5f;
        int   perSeg = 20;
        float heartScale = 0.04f;
        int heartSamples = 260;

        float blockWidth = 3*w + 2*gap;
        float heartWidth = heartScale * 32.f;
        float leftStart  = -(heartWidth*0.5f + gapHeart + blockWidth);
        float rightStart =  (heartWidth*0.5f + gapHeart);

        auto drawL = [&](float x0){
            poly({
                {x0,0,h},
                {x0,0,0},
                {x0+w,0,0}
            }, perSeg);
        };

        auto drawS = [&](float x0){
            float r = h * 0.25f ;          // 半圆半径
            glm::vec3 Ct = { x0 + r, 0, h - r };  // 上半圆中心
            glm::vec3 Cb = { x0 + r, 0, r     };  // 下半圆中心
            int arcSeg = 30;   // 半圆采样数
            // 上半圆：角度 90° -> 270°（从上向下绕一半，形成右侧突出）
            for(int i=0;i<=arcSeg;i++){
                float t   = float(i)/20;          // 0到1.5
                float ang = glm::pi<float>() * (t); // 0 -> 3π/2
                float x = Ct.x + r * std::cos(ang);
                float z = Ct.z + r * std::sin(ang);
                pts->push_back({x,0,z});
            }
            // 下半圆：角度 90° -> -90°（逆向采样，顶部到底部，形成左侧突出）
            for(int i=0;i<=arcSeg;i++){
                float t   = float(i)/20;          // 0..1
                float ang = glm::pi<float>() * (0.5f - t); // π/2 -> -π
                float x = Cb.x + r * std::cos(ang);
                float z = Cb.z + r * std::sin(ang);
                pts->push_back({x,0,z});
            }
        };

        auto drawH = [&](float x0){
            seg({x0,0,0},{x0,0,h}, perSeg);
            seg({x0+w,0,0},{x0+w,0,h}, perSeg);
            seg({x0,0,h*0.5f},{x0+w,0,h*0.5f}, perSeg);
        };

        auto drawQ = [&](float x0){
            int n=100;
            float r = h*0.5f;
            float cx = x0 + w*0.6f;
            float cz = h*0.5f;
            for(int i=0;i<=n;i++){
                float t = glm::two_pi<float>()*float(i)/n;
                float x = cx + r*0.6f*std::cos(t);
                float z = cz + r*std::sin(t);
                pts->push_back({x,0,z});
            }
            seg({cx,0,cz},{x0 + 1.2f * w,0,0}, perSeg);
        };

        auto drawHeart = [&](){
            for(int i=0;i<=heartSamples;i++){
                float t = glm::two_pi<float>()*float(i)/heartSamples;
                float x = heartScale * 16.f * std::pow(std::sin(t),3);
                float z = heartScale * (13.f*std::cos(t)-5.f*std::cos(2.f*t)-2.f*std::cos(3.f*t)-std::cos(4.f*t));
                pts->push_back({x,0,z + h*0.5f});
            }
        };

        {
            float x = leftStart;
            drawL(x); x += w + gap;
            drawS(x); x += w + gap;
            drawH(x);
        }
        drawHeart();
        {
            float x = rightStart;
            drawL(x); x += w + gap;
            drawH(x); x += w + gap;
            drawQ(x);
        }

        bool  flipZ = true;
        float globalScale = 0.30f; // 可再调小
        float minX=1e9f,maxX=-1e9f,minZ=1e9f,maxZ=-1e9f;
        for(auto const &p:*pts){
            minX = std::min(minX,p.x); maxX = std::max(maxX,p.x);
            minZ = std::min(minZ,p.z); maxZ = std::max(maxZ,p.z);
        }
        float cx = 0.5f*(minX+maxX);
        float cz = 0.5f*(minZ+maxZ);
        for(auto &p:*pts){
            p.x = (p.x - cx) * globalScale;
            float zLocal = (p.z - cz);
            if (flipZ) zLocal = -zLocal;
            p.z = zLocal * globalScale;
        }

        return pts;
    }

    
    static Eigen::VectorXf glm2eigen(std::vector<glm::vec3> const & glm_v) {
        Eigen::VectorXf v = Eigen::Map<Eigen::VectorXf const, Eigen::Aligned>(reinterpret_cast<float const *>(glm_v.data()), static_cast<int>(glm_v.size() * 3));
        return v;
    }

    static std::vector<glm::vec3> eigen2glm(Eigen::VectorXf const & eigen_v) {
        return std::vector<glm::vec3>(
            reinterpret_cast<glm::vec3 const *>(eigen_v.data()),
            reinterpret_cast<glm::vec3 const *>(eigen_v.data() + eigen_v.size())
        );
    }

    static Eigen::SparseMatrix<float> CreateEigenSparseMatrix(std::size_t n, std::vector<Eigen::Triplet<float>> const & triplets) {
        Eigen::SparseMatrix<float> matLinearized(n, n);
        matLinearized.setFromTriplets(triplets.begin(), triplets.end());
        return matLinearized;
    }

    // solve Ax = b and return x
    static Eigen::VectorXf ComputeSimplicialLLT(
        Eigen::SparseMatrix<float> const & A,
        Eigen::VectorXf const & b) {
        auto solver = Eigen::SimplicialLLT<Eigen::SparseMatrix<float>>(A);
        return solver.solve(b);
    }

    void AdvanceMassSpringSystem(MassSpringSystem & system, float const dt) {
        // 增加小常量防止除零
        constexpr float LEN_EPS = 1e-8f;
        constexpr float REG_EPS = 1e-6f;
        constexpr float FIXED_BIG = 1e9f;

        // 1. 求y
        std::vector<glm::vec3> extforces(system.Positions.size(), glm::vec3(0, -system.Gravity, 0));
        std::vector<glm::vec3> y = eigen2glm(
            glm2eigen(system.Positions) + 
            dt * glm2eigen(system.Velocities) + 
            dt * dt * glm2eigen(extforces) / system.Mass); 

        // 2. 求 grad(E)
        std::vector<glm::vec3> energy(system.Positions.size(), glm::vec3(0)); // gradE
        for (const auto spring : system.Springs){
            auto const p0 = spring.AdjIdx.first;
            auto const p1 = spring.AdjIdx.second;
            glm::vec3 const x01 = system.Positions[p1] - system.Positions[p0];
            float len = glm::length(x01);
            float useLen = std::max(len, LEN_EPS); //防止过小
            glm::vec3 const e01 = x01 / useLen;
            glm::vec3 grad = system.Stiffness * (useLen - spring.RestLength) * e01; // dE/dx
            energy[p0] -= grad;
            energy[p1] += grad;
        }
        Eigen::VectorXf g = system.Mass / (dt*dt) * (glm2eigen(system.Positions) - glm2eigen(y)) + glm2eigen(energy);

        // 3. 求 Hesse 矩阵（稀疏三元组）
        std::vector<Eigen::Triplet<float>> triplets;
        std::vector<glm::mat3> diag(system.Positions.size(), glm::mat3(0.0f));
        for (const auto spring : system.Springs){
            auto const p0 = spring.AdjIdx.first;
            auto const p1 = spring.AdjIdx.second;
            glm::vec3 const x01 = system.Positions[p1] - system.Positions[p0];
            float len = glm::length(x01);
            float useLen = std::max(len, LEN_EPS);
            glm::vec3 const e01 = x01 / useLen;
            glm::mat3 tmp = glm::outerProduct(e01, e01); 
            glm::mat3 H = system.Stiffness * tmp +
                          system.Stiffness * (1.0f - spring.RestLength / useLen) * (glm::mat3(1.0f) - tmp);
            diag[p0] += H;
            diag[p1] += H;
            for (int c = 0; c < 3; ++c){
                for (int r = 0; r < 3; ++r){
                    float v = H[c][r];
                    triplets.emplace_back(3*p0 + r, 3*p1 + c, -v);
                    triplets.emplace_back(3*p1 + r, 3*p0 + c, -v);
                }
            }
        }

        // 4. 对角块 + 质量项 
        for (int i = 0; i < (int)system.Positions.size(); ++i) {
            diag[i] += glm::mat3(system.Mass / (dt * dt));
            for (int c = 0; c < 3; ++c){
                for (int r = 0; r < 3; ++r){
                    float v = diag[i][c][r];
                    triplets.emplace_back(3*i + r, 3*i + c, v);
                }
            }
        }

        auto Hesse = CreateEigenSparseMatrix(3 * system.Positions.size(), triplets);

        // 5. 求解 H * deltaX = -g
        Eigen::VectorXf rhs = -g;
        Eigen::VectorXf sol = ComputeSimplicialLLT(Hesse, rhs);

        auto deltaX = eigen2glm(sol);
        std::vector<glm::vec3> newPositions = system.Positions;
        for (std::size_t i = 0; i < system.Positions.size(); ++i){
            if (system.Fixed[i]) {
                newPositions[i] = system.Positions[i];
            } else {
                newPositions[i] = system.Positions[i] + deltaX[i];
            }
        }
        
        // 6. 计算新的速度
        for (size_t i = 0; i < system.Positions.size(); ++i) {
            if (system.Fixed[i]) {
                system.Velocities[i] = glm::vec3(0.0f);
            } else {
                system.Velocities[i] = (newPositions[i] - system.Positions[i]) / dt;
                if (glm::length2(system.Velocities[i]) < 1e-12f) system.Velocities[i] = glm::vec3(0.0f);
            }
        }

        system.Positions = newPositions;
    }
}
