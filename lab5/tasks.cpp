#include "Labs/5-Visualization/tasks.h"

#include <numbers>
#include <unordered_map>
#include <functional>

using VCX::Labs::Common::ImageRGB;
namespace VCX::Labs::Visualization {

    struct CoordinateStates {
    public:
        static CoordinateStates& getInstance(std::vector<Car> const& data){
            static CoordinateStates cs(data);
            return cs;
        }
        
        void Paint(Common::ImageRGB& input){
            SetBackGround(input, backgroundColor);
            PrintText(input, wordColor, {0.5, 0.07}, 0.03,"Parallel Coordinates Visualization");
            //first out ranger
            for (const auto& car: data){
                std::vector<float> position(7);
                for (int idx = 0; idx < 7; idx++){
                    position[idx] = getLevel(car, idx);
                }
                float primeVal = position[primeIdx];
                glm::vec4 color{0.7f};
                float r = primeVal * colTop + (1 - primeVal) * colBot;
                if (r >= chosenTop && r <= chosenBot)
                    continue; 
                for (int idx = 0; idx < 6; idx++){
                    float p = position[idx];
                    float pnext = position[idx+1];
                    DrawLine(input, color, 
                        {0.5 + colHspace*(-3 + idx), p * colTop + (1 - p) * colBot},
                        {0.5 + colHspace*(-2 + idx), pnext * colTop + (1 - pnext) * colBot},
                        0.8
                    );
                }
            }
            // then in ranger
            for (const auto& car: data){
                std::vector<float> position(7);
                for (int idx = 0; idx < 7; idx++){
                    position[idx] = getLevel(car, idx);
                }
                float primeVal = position[primeIdx];
                glm::vec4 color = primeVal * hotColor + (1 - primeVal) * coldColor;;
                float r = primeVal * colTop + (1 - primeVal) * colBot;
                if (r <= chosenTop || r >= chosenBot) 
                    continue;
                for (int idx = 0; idx < 6; idx++){
                    float p = position[idx];
                    float pnext = position[idx+1];
                    DrawLine(input, color, 
                        {0.5 + colHspace*(-3 + idx), p * colTop + (1 - p) * colBot},
                        {0.5 + colHspace*(-2 + idx), pnext * colTop + (1 - pnext) * colBot},
                        0.8
                    );
                }
            }
            for (int colidx = -3; colidx < 4; colidx++){
                DrawFilledRect(input, colColor, {0.5 + colHspace*colidx - 0.5*colWidth, colTop-0.01}, {colWidth, colBot-colTop+0.02});
                if (colidx + 3 == primeIdx)
                    DrawFilledRect(input, {glm::vec3(float(0.6)*hotColor + float(0.4)*coldColor),0.6}, {0.5 + colHspace*colidx - 0.5*colWidth, chosenTop}, {colWidth, chosenBot-chosenTop});
                DrawLine(input,glm::vec4{0.3}, {0.5 + colHspace*colidx, colTop-0.01}, {0.5 + colHspace*colidx, colBot+0.01},1);
                DrawRect(input,glm::vec4{1.0}, {0.5 + colHspace*colidx - 0.5*colWidth, colTop-0.01}, {colWidth, colBot-colTop+0.02},1);
                PrintText(input, wordColor,{0.5 + colHspace*colidx, colTop-0.04},0.02, title[colidx+3]);
                PrintText(input, wordColor,{0.5 + colHspace*colidx, colTop-0.02},0.015, CmaxParam[colidx+3]);
                PrintText(input, wordColor,{0.5 + colHspace*colidx, colBot+0.025},0.015, CminParam[colidx+3]);
            }
        }

        bool isInRec(InteractProxy const& proxy, glm::vec2 leftTop, glm::vec2 size){
            glm::vec2 pos = proxy.MousePos();
            return pos.x >= leftTop.x && pos.x <= leftTop.x + size.x && pos.y >= leftTop.y && pos.y <= leftTop.y + size.y;
        }

        bool update(InteractProxy const & proxy ){
            ImGui::SetMouseCursor(ImGuiMouseCursor_Arrow); // set to arrow
            if (!proxy.IsHovering()) return false;
            for (int colidx = 0; colidx < 7; colidx ++){
                if (isInRec(proxy, {0.5 + colHspace*(-3 + colidx) - colWidth, colTop-0.01}, {2 * colWidth, colBot-colTop+0.02})){
                    ImGui::SetMouseCursor(ImGuiMouseCursor_Hand); // set to hand
                    if (proxy.IsClicking()){
                        primeIdx = colidx;
                        chosenBot = colBot + 0.01;
                        chosenTop = colTop - 0.01;
                    return true;
                }
                }
            }
            if (proxy.IsDragging()){
                ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeAll); // set to hand
                for (int colidx = 0; colidx < 7; colidx ++){
                    if (isInRec(proxy, {0.5 + colHspace*(-3 + colidx) - colWidth, colTop-0.01}, {2 * colWidth, colBot-colTop+0.02})){
                        startpos = proxy.DraggingStartPoint();
                        primeIdx = colidx;
                    }
                }
                if (startpos.x!=0.0f){
                    glm::vec2 curpos = proxy.MousePos();
                    chosenBot = std::max(startpos.y, curpos.y);
                    chosenTop = std::min(startpos.y, curpos.y);
                }
                return true;
            }
            else{
                startpos = glm::vec2{0.0f};
            }
            return false;
        }

    private:
        std::vector<Car> const& data;
        std::vector<Common::ImageRGB> figure;
        std::vector<std::string> title = {"mileage","cylinders","displacement","horse power", "weight", "acceleration(0-60mph)","year"};
        std::vector<std::string> CminParam;
        std::vector<std::string> CmaxParam;
        Car Cmin;
        Car Cmax;
        int primeIdx = 0;
        float colTop = 0.18;
        float colBot = 0.68;
        float colHspace = 0.14;
        float colWidth = 0.01;
        float chosenTop = colTop - 0.01;
        float chosenBot = colBot + 0.01;
        glm::vec4 hotColor = { 0.7, 0.17, 0.17, 0.9};
        glm::vec4 coldColor = { 0.4, 0.4, 0.6, 0.9};
        glm::vec4 colColor = {0.6, 0.6, 0.6, 0.6};
        glm::vec4 backgroundColor = {0.95, 0.95,0.95,1.0};
        glm::vec4 wordColor = {0.0, 0.0, 0.0, 1.0};
        glm::vec2 startpos = {0.0f, 0.0f};

        float getLevel(const Car& c, int colIdx){
            float min = get[colIdx](Cmin);
            float max = get[colIdx](Cmax);
            if (max == min) return 0.5f;
            float val = get[colIdx](c);
            return (val-min)/(max-min);
        }

        std::vector<std::function<float(const Car&)>> get = {
            [](const Car& c){return c.mileage;},
            [](const Car& c){return c.cylinders;},
            [](const Car& c){return c.displacement;},
            [](const Car& c){return c.horsepower;},
            [](const Car& c){return c.weight;},
            [](const Car& c){return c.acceleration;},
            [](const Car& c){return c.year;},
        };

        CoordinateStates(std::vector<Car> const & data):data(data){
            using It = std::vector<Car>::const_iterator;
            std::vector<It> min_it(7);
            std::vector<It> max_it(7);
            std::vector<float> min_param(7);
            for (int i = 0; i < 7; i++){
                min_it[i] = std::min_element(data.begin(),data.end(),[&](Car const& a, Car const& b){return get[i](a) < get[i](b);});
                max_it[i] = std::max_element(data.begin(),data.end(),[&](Car const& a, Car const& b){return get[i](a) < get[i](b);});
            }
            Cmin = Car({min_it[0]->mileage,min_it[1]->cylinders,min_it[2]->displacement,min_it[3]->horsepower,min_it[4]->weight,min_it[5]->acceleration,min_it[6]->year});
            Cmax = Car({max_it[0]->mileage,max_it[1]->cylinders,max_it[2]->displacement,max_it[3]->horsepower,max_it[4]->weight,max_it[5]->acceleration,max_it[6]->year});
            for (int i = 0; i < 7;i++){
                CminParam.push_back(std::to_string(int(get[i](Cmin))));
                CmaxParam.push_back(std::to_string(int(get[i](Cmax))));
            }
        }
    };

    bool PaintParallelCoordinates(Common::ImageRGB & input, InteractProxy const & proxy, std::vector<Car> const & data, bool force) {
        // your code here
        // for example: 
        //   static CoordinateStates states(data);
        //   SetBackGround(input, glm::vec4(1));
        //   ...
        CoordinateStates& states = CoordinateStates::getInstance(data);
        bool change = states.update(proxy);
        if (!force && !change ) return false;
        states.Paint(input);
        return true;
    }

    void LIC(ImageRGB & output, Common::ImageRGB const & noise, VectorField2D const & field, int const & step) {
        // your code here
        size_t h = field.size.first;
        size_t w = field.size.second;
        auto stepToBoundary = [](float pos, float dir) {
            if (dir > 0) return (std::floor(pos) + 1.0f - pos) / dir;
            if (dir < 0) return (pos - (std::ceil(pos) - 1.0f)) / -dir;
            return std::numeric_limits<float>::infinity();
        };
        for (int i = 0; i < h; i++){
            for (int j = 0; j < w; j++){
                float y = i;
                float x = j;

                glm::vec3 forward_sum {0.0f};
                float forward_total {0.0f};

                for (int k = 0; k < step; k++){
                    auto v = field.At((int)y,(int)x);
                    float dx = v[1];
                    float dy = v[0];
                    float dt = std::min(stepToBoundary(x, dx), stepToBoundary(y, dy));
                    x = std::min(std::max(x + dx * dt, 0.0f), (float)w - 1);
                    y = std::min(std::max(y + dy * dt, 0.0f), (float)h - 1);
                    float weight = std::pow(std::cos(0.46 * k), 2);
                    forward_sum += noise.At((int)y,(int)x) * weight;
                    forward_total += weight;
                }

                x = j;
                y = i;
                glm::vec3 backward_sum {0.0f};
                float backward_total {0.0f};

                for (int k = 0; k < step; k++){
                    auto v = field.At((int)y,(int)x);
                    float dx = - v[1];
                    float dy = - v[0];
                    float dt = std::min(stepToBoundary(x, dx), stepToBoundary(y, dy));
                    x = std::min(std::max(x + dx * dt, 0.0f), (float)w - 1);
                    y = std::min(std::max(y + dy * dt, 0.0f), (float)h - 1);
                    float weight = std::pow(std::cos(- 0.46 * k), 2);
                    backward_sum += noise.At((int)y,(int)x) * weight;
                    backward_total += weight;
                }

                output.At(i,j) = (forward_sum + backward_sum) / (forward_total + backward_total);
            }
        }
    }
}; // namespace VCX::Labs::Visualization