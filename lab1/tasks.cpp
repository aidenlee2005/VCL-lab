#include <random>

#include <spdlog/spdlog.h>

#include "Labs/1-Drawing2D/tasks.h"

using VCX::Labs::Common::ImageRGB;

namespace VCX::Labs::Drawing2D {
    /******************* 1.Image Dithering *****************/
    void DitheringThreshold(
        ImageRGB &       output,
        ImageRGB const & input) {
        for (std::size_t x = 0; x < input.GetSizeX(); ++x)
            for (std::size_t y = 0; y < input.GetSizeY(); ++y) {
                glm::vec3 color = input.At(x, y);
                output.At(x, y) = {
                    color.r > 0.5 ? 1 : 0,
                    color.g > 0.5 ? 1 : 0,
                    color.b > 0.5 ? 1 : 0,
                };
            }
    }

    void DitheringRandomUniform(
        ImageRGB &       output,
        ImageRGB const & input) {
        for (std::size_t x = 0; x < input.GetSizeX();++x){
            for (std::size_t y = 0; y < input.GetSizeY();++y){
                glm::vec3 color = input.At(x,y);
                float t = (float)rand()/RAND_MAX - 0.5f;
                color.r += t;
                color.g += t;
                color.b += t;
                output.At(x, y) = {
                    color.r > 0.5 ? 1 : 0,
                    color.g > 0.5 ? 1 : 0,
                    color.b > 0.5 ? 1 : 0,
                };                
            }
        }
    }

    void DitheringRandomBlueNoise(
        ImageRGB &       output,
        ImageRGB const & input,
        ImageRGB const & noise) {
        for (std::size_t x = 0; x < input.GetSizeX();++x){
            for (std::size_t y = 0; y < input.GetSizeY();++y){
                glm::vec3 color = input.At(x,y);
                glm::vec3 n = noise.At(x % noise.GetSizeX(),y % noise.GetSizeY());
                float t = n.r - 0.5;
                color.r += t;
                color.g += t;
                color.b += t;
                output.At(x, y) = {
                    color.r > 0.5 ? 1 : 0,
                    color.g > 0.5 ? 1 : 0,
                    color.b > 0.5 ? 1 : 0,
                };                
            }
        }
    }

    void DitheringOrdered(
        ImageRGB &       output,
        ImageRGB const & input) {
        for (std::size_t x = 0; x < input.GetSizeX();++x){
            for (std::size_t y = 0 ;y<input.GetSizeY();++y){
                glm::vec3 color = input.At(x,y);
                int M[3][3] = {{6,8,4},{1,0,3},{5,2,7}};
                for (int i = 0;i<3;i++){
                    for (int j = 0;j<3;j++){
                        output.At(3*x+i,3*y+j) = {
                            color.r > M[i][j]/9.0 ? 1: 0,
                            color.g > M[i][j]/9.0 ? 1: 0,
                            color.b > M[i][j]/9.0 ? 1: 0,
                        };
                    }
                }

            }
        }
    }

    void DitheringErrorDiffuse(
        ImageRGB &       output,
        ImageRGB const & input) {
        std::size_t width = input.GetSizeX();
        std::size_t height = input.GetSizeY();
        std::vector<std::vector<float>> tmp(height, std::vector<float>(width));
        for (std::size_t y = 0; y < height; ++y) {
            for (std::size_t x = 0; x < width; ++x) {
                tmp[y][x] = input.At(x, y).r;
            }
        }
    
        for (std::size_t y = 0; y < height; ++y) {
            for (std::size_t x = 0; x < width; ++x) {
                float oldPixel = tmp[y][x];
                float newPixel = oldPixel > 0.5f ? 1.0f : 0.0f;
                float error = oldPixel - newPixel;
                output.At(x, y) = {newPixel, newPixel, newPixel};
                // 扩散误差到相邻像素
                if (x + 1 < width) {
                    tmp[y][x + 1] += error * 7.0f / 16.0f;  // 右
                }
                if (y + 1 < height) {
                    if (x > 0) {
                        tmp[y + 1][x - 1] += error * 3.0f / 16.0f;  // 左下
                    }
                    tmp[y + 1][x] += error * 5.0f / 16.0f;  // 下
                    if (x + 1 < width) {
                        tmp[y + 1][x + 1] += error * 1.0f / 16.0f;  // 右下
                    }
                }
            }
        }
    }

    /******************* 2.Image Filtering *****************/
    void Blur(
        ImageRGB &       output,
        ImageRGB const & input) {
        // your code here:
        for(std::size_t x = 0; x < input.GetSizeX(); ++x){
            for(std::size_t y = 0; y < input.GetSizeY();++y){
                glm::vec3 sum = {0.0f, 0.0f, 0.0f};
                for (int i = -1; i<=1;i++){
                    for (int j = -1;j<=1;j++){
                        if (x+i == -1 || x+i == input.GetSizeX() || y+j == -1 || y+j == input.GetSizeY()){
                            continue;
                        }
                        glm::vec3 pixel = input.At(x+i, y+j);
                        float t = 1.0/9;
                        sum += pixel * t;
                    }
                }
                output.At(x,y) = sum;
            }
        }
    }

    void Edge(
        ImageRGB &       output,
        ImageRGB const & input) {
        float vertical[3][3] = {
            {-1.0, 0.0, 1.0},
            {-2.0, 0.0, 2.0},
            {-1.0, 0.0, 1.0},
        };
        float horizontal[3][3] = {
            {-1.0, -2.0, -1.0},
            {0.0, 0.0, 0.0},
            {1.0, 2.0, 1.0},
        };
        for (std::size_t x = 0; x < input.GetSizeX();++x){
            for (std::size_t y = 0; y<input.GetSizeY();++y){
                glm::vec3 sum_v = {0.0f, 0.0f, 0.0f};
                glm::vec3 sum_h = {0.0f, 0.0f, 0.0f};
                for (int i = -1; i<=1;i++){
                    for (int j = -1;j<=1;j++){
                        if (x+i == -1 || x+i == input.GetSizeX() || y+j == -1 || y+j == input.GetSizeY()){
                            continue;
                        }
                        glm::vec3 pixel = input.At(x+i,y+j);
                        float t_v = vertical[j+1][i+1];
                        float t_h = horizontal[j+1][i+1];
                        sum_v += pixel * t_v;
                        sum_h += pixel * t_h;
                    }
                }
                output.At(x,y) = {
                    sqrt(sum_v.r * sum_v.r + sum_h.r * sum_h.r),
                    sqrt(sum_v.g * sum_v.g + sum_h.g * sum_h.g),
                    sqrt(sum_v.b * sum_v.b + sum_h.b * sum_h.b),
                };
            }
        }
    }

    /******************* 3. Image Inpainting *****************/
    void Inpainting(
        ImageRGB &         output,
        ImageRGB const &   inputBack,
        ImageRGB const &   inputFront,
        const glm::ivec2 & offset) {
        output             = inputBack;
        std::size_t width  = inputFront.GetSizeX();
        std::size_t height = inputFront.GetSizeY();
        glm::vec3 * g      = new glm::vec3[width * height];
        memset(g, 0, sizeof(glm::vec3) * width * height);
        // set boundary condition
        for (std::size_t y = 0; y < height; ++y) {
            // 左边界：g + inputFront = inputBack
            g[y * width] = inputBack.At(offset.x, y + offset.y) - inputFront.At(0, y);
            // 右边界
            g[y * width + width - 1] = inputBack.At(offset.x + width - 1, y + offset.y) - inputFront.At(width - 1, y);
        }
        for (std::size_t x = 0; x < width; ++x) {
            // 上边界
            g[x] = inputBack.At(x + offset.x, offset.y) - inputFront.At(x, 0);
            // 下边界
            g[(height - 1) * width + x] = inputBack.At(x + offset.x, offset.y + height - 1) - inputFront.At(x, height - 1);
        }

        // Jacobi iteration, solve Ag = b
        for (int iter = 0; iter < 8000; ++iter) {
            for (std::size_t y = 1; y < height - 1; ++y)
                for (std::size_t x = 1; x < width - 1; ++x) {
                    g[y * width + x] = (g[(y - 1) * width + x] + g[(y + 1) * width + x] + g[y * width + x - 1] + g[y * width + x + 1]);
                    g[y * width + x] = g[y * width + x] * glm::vec3(0.25);
                }
        }

        for (std::size_t y = 0; y < inputFront.GetSizeY(); ++y)
            for (std::size_t x = 0; x < inputFront.GetSizeX(); ++x) {
                glm::vec3 color = g[y * width + x] + inputFront.At(x, y);
                output.At(x + offset.x, y + offset.y) = color;
            }
        delete[] g;
    }

    /******************* 4. Line Drawing *****************/
    void DrawLine(
        ImageRGB &       canvas,
        glm::vec3 const  color,
        glm::ivec2 const p0,
        glm::ivec2 const p1) {
        // your code here:
        int x1 = p0.x; int y1 = p0.y;
        int x2 = p1.x; int y2 = p1.y;
        if (x1 == x2 && y1 == y2) return;
        if (x1 == x2){
            if (y1 < y2){
                for (int i = y1; i<=y2; i++){
                    canvas.At(x1, i) = color;
                }
            }
            else{
                for (int i = y1; i>=y2; i--){
                    canvas.At(x1, i) = color;
                }
            }
            return;
        }
        if (y1 == y2){
            if (x1 < x2){
                for (int i = x1; i<=x2; i++){
                    canvas.At(i, y1) = color;
                }
            }
            else{
                for (int i = x1; i>=x2; i--){
                    canvas.At(i, y1) = color;
                }
            }
            return;
        }
        
        if (abs(x1-x2) >= abs(y1-y2)){
            int y = y1;
            int dx = 2 * abs(x2 - x1);
            int dy = 2 * abs(y2 - y1);
            int dydx = dy - dx;
            int F = dy - dx / 2;
            
            int x_diff = (x1 < x2) ? 1 : -1;
            int y_diff = (y1 < y2) ? 1 : -1;
            for (int x = x1; x_diff * x <= x_diff * x2; x += x_diff){
                canvas.At(x, y) = color;
                if (F < 0)
                    F += dy;
                else{
                    y += y_diff;
                    F += dydx;
                }
            }
        }
        else{
            int x = x1;
            int dx = 2 * abs(x2 - x1);
            int dy = 2 * abs(y2 - y1);
            int dxdy = dx - dy;
            int F = dx - dy / 2;
            
            int x_diff = (x1 < x2) ? 1 : -1;
            int y_diff = (y1 < y2) ? 1 : -1;
            for (int y = y1; y_diff * y <= y_diff * y2; y += y_diff){
                canvas.At(x, y) = color;
                if (F < 0)
                    F += dx;
                else{
                    x += x_diff;
                    F += dxdy;
                }
            }
        }
    }

    /******************* 5. Triangle Drawing *****************/
    void DrawTriangleFilled(
        ImageRGB &       canvas,
        glm::vec3 const  color,
        glm::ivec2 const p0,
        glm::ivec2 const p1,
        glm::ivec2 const p2) {
        // your code here:
        int ymin = (p0.y < p1.y) ? (p0.y < p2.y ? p0.y : p2.y) : (p1.y < p2.y ? p1.y : p2.y);
        int ymax = (p0.y > p1.y) ? (p0.y > p2.y ? p0.y : p2.y) : (p1.y > p2.y ? p1.y : p2.y);
        int xmin = (p0.x < p1.x) ? (p0.x < p2.x ? p0.x : p2.x) : (p1.x < p2.x ? p1.x : p2.x);
        int xmax = (p0.x > p1.x) ? (p0.x > p2.x ? p0.x : p2.x) : (p1.x > p2.x ? p1.x : p2.x);
        auto edge = [](const glm::ivec2& a, const glm::ivec2& b, int x, int y) {
            return (b.x - a.x) * (y - a.y) - (b.y - a.y) * (x - a.x);
        };
        for (int y = ymin; y <= ymax; ++y) {
            for (int x = xmin; x <= xmax; ++x) {
                int e0 = edge(p0, p1, x, y);
                int e1 = edge(p1, p2, x, y);
                int e2 = edge(p2, p0, x, y);
                // 允许边界在三角形内
                if ((e0 >= 0 && e1 >= 0 && e2 >= 0) || (e0 <= 0 && e1 <= 0 && e2 <= 0)) {
                    canvas.At(x, y) = color;
                }
            }
        }
    }

    /******************* 6. Image Supersampling *****************/
    void Supersample(
        ImageRGB &       output,
        ImageRGB const & input,
        int              rate) {
        // your code here:
        int w_out = output.GetSizeX();
        int h_out = output.GetSizeY();
        int w_in = input.GetSizeX();
        int h_in = input.GetSizeY();
        glm::vec3 m = {0.0f, 0.0f, 0.0f};
        const std::size_t newwidth = w_out * rate;
        const std::size_t newheight = h_out * rate;
        ImageRGB inputmodify = VCX::Labs::Common::CreatePureImageRGB(newwidth, newheight, m);

        for (std::size_t x = 0; x < newwidth; ++x){
            for (std::size_t y = 0; y < newheight; ++y){
                float srcx = (x + 0.5f) * w_in / newwidth - 0.5f;
                float srcy = (y + 0.5f) * h_in / newheight - 0.5f;
                int x0 = std::clamp(int(floor(srcx)), 0, w_in - 1);
                int x1 = std::clamp(x0 + 1, 0, w_in - 1);
                int y0 = std::clamp(int(floor(srcy)), 0, h_in - 1);
                int y1 = std::clamp(y0 + 1, 0, h_in - 1);

                float dx = srcx - x0;
                float dy = srcy - y0;
                glm::vec3 P0 = input.At(x0,y0);
                glm::vec3 P1 = input.At(x0,y1);
                glm::vec3 Q0 = input.At(x1,y0);
                glm::vec3 Q1 = input.At(x1,y1);

                glm::vec3 color = (P0 * (1-dy) + P1 * dy) * (1-dx) + (Q0 * (1-dy) + Q1 * dy) * dx;
                inputmodify.At(x,y) = color;
            }
        }
        for (int x = 0; x < w_out ; ++x){
            for (int y = 0; y < h_out; ++y){
                glm::vec3 sum{0.0f, 0.0f, 0.0f};
                for (int i = 0; i < rate; ++i){
                    for (int j = 0; j < rate; ++j){
                        sum += glm::vec3(inputmodify.At(x*rate + i, y*rate + j));
                    }
                }
                output.At(x,y) = sum / float(rate*rate);
            }
        }
    }

    /******************* 7. Bezier Curve *****************/
    // Note: Please finish the function [DrawLine] before trying this part.
    glm::vec2 CalculateBezierPoint(
        std::span<glm::vec2> points,
        float const          t) {
        // your code here:
        int cnt = points.size();
        std::vector<glm::vec2> cpy;
        for (int i = 0;i < cnt; i++){
            cpy.push_back(points[i]);
        }
        for(int j = 1 ; j < cnt ; j++){
            for(int i = 0; i < cnt - j ; i++){
                cpy[i] = cpy[i]* (1-t) + cpy[i+1]*t;
            }
        }
        return cpy[0];
    }
} // namespace VCX::Labs::Drawing2D