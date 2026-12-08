#include "raytracer.h"
#include "raytracescene.h"
#include <QtConcurrent/QtConcurrent>
#include "utils/aabb.h"
#include "utils/lightmodel.h"

RayTracer::RayTracer(Config config) :
    m_config(config)
{}



const RayTracer::Config& RayTracer::getConfig() const{
    return this->m_config;
}


const std::optional<Intersection> RayTracer::traceRay(glm::vec4 eye_world, glm::vec4 d_world, const RayTraceScene &scene) const{
    std::optional<Intersection> closest_i;
    std::optional<Intersection> candidate_i;
    if(scene.getAABB()){
        closest_i = scene.getAABB().value()->getIntersection(eye_world, d_world);
    }
    else{
        for(const auto& shape : scene.getRenderData().shapes){
            candidate_i = shape->getIntersection(eye_world, d_world);
            if(candidate_i && (!closest_i || candidate_i->t < closest_i->t)){
                closest_i = candidate_i;
            }
        }
    }
    return closest_i;


}

void RayTracer::generateSampleDirections(std::vector<glm::vec4>& sampleDirections,
                                         glm::vec4& eye_view,
                                         const glm::mat4& view_to_world,
                                         float U, float V, float k,
                                         float height, float width,
                                         int pixel_i, int pixel_j,
                                         std::uniform_real_distribution<float> uni, std::mt19937 rng){
    int num_samples = this->getConfig().samplesPerPixel;
    float a = std::round(std::sqrt(num_samples));


    for(int i = 0; i < int(a); i++){
        for(int j = 0; j < int(a); j++){
            float x;
            float y;
            if(this->getConfig().superSamplerPattern == SuperSamplerPattern::Random){
                x = (pixel_i+uni(rng))/width-0.5; //the middle of the pixel
                y = (height - pixel_j - uni(rng))/height-0.5; //the middle of the pixel
            }
            else{
                x = (pixel_i + (1.f/(2.f*a) + i * (1.f/a) )) /width - .5f  ;//make sure these cast right
                y = (height - pixel_j - (1.f/(2.f*a) + j * (1.f/a) )) /height - .5f  ;//These might not cast right.. need to be careful
            }
            if(this->getConfig().superSamplerPattern == SuperSamplerPattern::Stratified){
                x += (1.f/(a) * uni(rng) - 1.f/(2.f*a))/width;
                y += (1.f/(a) * uni(rng) - 1.f/(2.f*a))/height;
            }
            auto uvk = glm::vec4(U*x , V*y , -k, 1);//k replaced with 1.0f
            auto d_view = (uvk - eye_view);
            auto d_world = view_to_world* glm::vec4(d_view.x,d_view.y,d_view.z, 0.0f);//0.0f because this is a direction
            sampleDirections[j * a + i ] = d_world;
        }
    }


    return;
}

void RayTracer::render(RGBA *imageData, const RayTraceScene &scene) {

    auto eye_view = glm::vec4(0.f,0.f,0.f, 1.f);//a point

    auto eye_world = scene.getCamera().getInvViewMatrix() * eye_view;
    float k = scene.getCamera().getFocalLength();

    float V = 2*k*std::tan((scene.getCamera().getHeightAngle())/2);

    float U = scene.getCamera().getAspectRatio() * V; // U/V = W/H -> U = W/H * V

    std::function<void(int,int)> renderPixel =
        !this->getConfig().enableSuperSample?
            std::function<void(int,int)>([&](int i, int j){
                float x = (i+0.5)/scene.width()-0.5; //the middle of the pixel
                float y = (scene.height() - j -0.5)/scene.height() - 0.5;//the middle of the pixel
                auto uvk = glm::vec4(U*x , V*y , -k, 1);
                auto d_view = uvk - eye_view;
                auto d_world =scene.getCamera().getInvViewMatrix()* glm::vec4(d_view.x,d_view.y,d_view.z, 0.0f);//0.0f because this is a direction
                auto color = RGBA{0,0,0,0};
                auto closest_i = traceRay(eye_world, glm::normalize(d_world), scene);
                if(closest_i){
                    color = getColor(eye_world, d_world,closest_i.value(),
                                     scene,
                                     *this);
                    color.a = 255.f;
                }
                if(color.a == 255){
                    imageData[j * scene.width() + i] = color;
                }
            } )
                                             :
            std::function<void(int,int)>([&](int i, int j){
                thread_local std::mt19937 rng{std::random_device{}()};
                thread_local std::uniform_real_distribution<float> uni(0.f, 1.f);
                thread_local std::vector<glm::vec4> sampleDirections;
                sampleDirections.resize(this->getConfig().samplesPerPixel);
                this->generateSampleDirections(sampleDirections, eye_view,scene.getCamera(). getInvViewMatrix(),
                                               U, V, k, scene.height(),scene.width(),i,j,
                                               uni, rng) ;
                auto new_color = RGBA{0,0,0,0};
                glm::vec3 sum_color(0.f);
                if(!this->getConfig().enableAdaptiveSampling){
                    for(auto d_world : sampleDirections){
                        auto closest_i = traceRay(eye_world, glm::normalize(d_world), scene);
                        if(closest_i){
                            new_color = getColor(eye_world, d_world,closest_i.value(),
                                                 scene,
                                                 *this);
                            sum_color[0] += new_color.r ;
                            sum_color[1] += new_color.g ;
                            sum_color[2] += new_color.b ;
                        }
                    }
                    sum_color /= this->getConfig().samplesPerPixel;
                }else{
                    //https://en.wikipedia.org/wiki/Algorithms_for_calculating_variance
                    int num_samples = this->getConfig().samplesPerPixel;
                    int a = std::round(std::sqrt(num_samples));

                    glm::vec3 new_color_vec(0.f);
                    glm::vec3 M2(0.f);
                    glm::vec3 old_sum_color;
                    int samples_taken = 0;
                    std::array<std::vector<glm::vec4>, 4> quadrants;

                    //randomize quadrant order to prevent phase alignment with quadrants
                    for(int i = 0; i < a; i++){
                        for(int j = 0; j < a ; j++){
                            if(i < a/2){
                                if(j < a/2){
                                    quadrants[0].push_back(sampleDirections[j*a + i]);
                                } else {
                                    quadrants[3].push_back(sampleDirections[j*a + i]);
                                }
                            } else {
                                if(j < a/2){
                                    quadrants[1].push_back(sampleDirections[j*a + i]);
                                } else {
                                    quadrants[2].push_back(sampleDirections[j*a + i]);
                                }
                            }
                        }
                    }
                    for(int i = 0; i < 4; i++){
                        std::shuffle(quadrants[i].begin(),quadrants[i].end(), rng);
                    }


                    for(int i = 0; i < num_samples/4; i++){
                        for(int m = 0; m < 4; m++){
                            auto d_world = quadrants[m][i];
                            auto closest_i = traceRay(eye_world, glm::normalize(d_world), scene);
                            if(closest_i){
                                new_color = getColor(eye_world, d_world,closest_i.value(),
                                                     scene,
                                                     *this);
                                new_color_vec = glm::vec3(new_color.r, new_color.g, new_color.b)/255.f;
                            }
                            samples_taken += 1;
                            auto change = (new_color_vec-sum_color)/float(samples_taken);
                            glm::vec3 old_sum_color = sum_color;
                            sum_color += change;
                            M2 += (new_color_vec - sum_color) * (new_color_vec - old_sum_color);
                            new_color_vec = glm::vec3(0.f);
                            m_totalSamples += 1;
                        }
                        if(glm::dot(M2/float(samples_taken), glm::vec3(1.f)) < this->getConfig().adaptiveSamplingThreshold){
                            break;
                        }
                    }
                    sum_color *= 255.f;
                }

                new_color.r = static_cast<std::uint8_t>( std::clamp(sum_color[0], 0.f, 255.f)) ;
                new_color.g = static_cast<std::uint8_t>( std::clamp(sum_color[1], 0.0f, 255.f)) ;
                new_color.b = static_cast<std::uint8_t>( std::clamp(sum_color[2], 0.0f, 255.f)) ;
                new_color.a = 255.f;
                imageData[j * scene.width() + i] = new_color;

            }) ;


    std::atomic<int> shared_index{0};
    auto run_thread = [&](){
        while(true){
            int n = shared_index.fetch_add(1);
            if(n < scene.height() * scene.width())
                renderPixel(n % scene.width(), n/scene.width());
            else
                break;
        }
    };

    auto thread_pool = QThreadPool::globalInstance();
    if(this->m_config.enableParallelism){
        int num_threads = QThread::idealThreadCount();
        for (int i = 0; i < num_threads; i++){
            thread_pool->start(run_thread);
        }
        thread_pool->waitForDone();
    }else{
        for(int i = 0; i < scene.width(); i++){
            for(int j = 0; j < scene.height(); j++){
                renderPixel(i,j);
            }
        }

    }
}
