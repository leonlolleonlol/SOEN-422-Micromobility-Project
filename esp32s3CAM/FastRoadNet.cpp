#include "FastRoadNet.h"
#include "FastRoadWeights.h"
#include <cmath>
#include <cstring>

#include "src/esp_nn/conv_s3.h"

namespace fast_road {
namespace {
struct Pixel { int red, green, blue; int luma() const { return (red + 2*green + blue + 2) >> 2; } };
Pixel read(const uint8_t *p) {
    const unsigned v = unsigned(p[0]) | (unsigned(p[1]) << 8);
    return {int(((v >> 11)*255 + 15)/31),int((((v >> 5)&63)*255 + 31)/63),int(((v&31)*255 + 15)/31)};
}
void prepare(const uint8_t *pixels, int w, int h, int8_t *out) {
    int xs[80];
    for (int x=0; x<80; ++x) xs[x] = 2*((2*x+1)*w/160);
    int ys[48];
    for (int y=0; y<48; ++y) ys[y]=(2*y+1)*h/96;
    for (int y=0; y<24; ++y) {
        const uint8_t *t=pixels+2*w*ys[2*y];
        const uint8_t *b=pixels+2*w*ys[2*y+1];
        for (int x=0; x<40; ++x, out+=8) {
            const Pixel group[] = {read(t+xs[2*x]),read(t+xs[2*x+1]),read(b+xs[2*x]),read(b+xs[2*x+1])};
            int red=0,green=0,blue=0,lo=255,hi=0;
            for (int j=0; j<4; ++j) {
                const Pixel &p=group[j]; const int light=p.luma();
                out[j]=int8_t(light-128); red+=p.red;green+=p.green;blue+=p.blue;
                lo=(std::min)(lo,light);hi=(std::max)(hi,light);
            }
            out[4]=int8_t(((red+2)>>2)-128);out[5]=int8_t(((green+2)>>2)-128);
            out[6]=int8_t(((blue+2)>>2)-128);out[7]=int8_t(hi-lo-128);
        }
    }
}

#if ROAD_NN_ESP32S3
struct ConvArgs {
    data_dims_t input,filter,output;
    conv_params_t params;
    quant_data_t quant;
    explicit ConvArgs(const Layer &l) :
        input{l.width,l.height,l.inputs,1},filter{l.kernel,l.kernel,l.inputs,l.outputs},
        output{l.width/l.stride,l.height/l.stride,l.outputs,1},
        params{0,0,{l.stride,l.stride},{l.kernel/2,l.kernel/2},{1,1},{l.rectify ? 0 : -128,127}},
        quant{const_cast<int32_t*>(l.shift),const_cast<int32_t*>(l.multiplier)} {}
};
void convolution(const Layer &l,const int8_t *src,int8_t *dst) {
    ConvArgs c(l);
    road_nn_conv_s8(&c.input,src,&c.filter,l.weights,l.bias,&c.output,dst,&c.params,&c.quant);
}
#else
// Portable, integer-only convolution used to score the deployed weights on held-out photos.
int requant(int32_t x,int32_t multiplier,int shift) {
    const int left=(std::max)(0,shift),right=(std::max)(0,-shift);
    const int64_t product=int64_t(x)*(int64_t(1)<<left)*multiplier;
    const int64_t nudge=product>=0 ? (int64_t(1)<<30) : 1-(int64_t(1)<<30);
    const int32_t high=int32_t((product+nudge)/(int64_t(1)<<31));
    if (!right) return high;
    const int32_t mask=(int32_t(1)<<right)-1;
    return (high>>right)+((high&mask)>((mask>>1)+(high<0)));
}
void convolution(const Layer &l,const int8_t *src,int8_t *dst) {
    const int ow=l.width/l.stride,oh=l.height/l.stride,pad=l.kernel/2;
    for (int y=0;y<oh;++y) for (int x=0;x<ow;++x) for (int o=0;o<l.outputs;++o) {
        int32_t acc=l.bias[o];
        const int8_t *filter=l.weights+o*l.kernel*l.kernel*l.inputs;
        for (int ky=0;ky<l.kernel;++ky) for (int kx=0;kx<l.kernel;++kx) {
            const int sy=y*l.stride+ky-pad,sx=x*l.stride+kx-pad;
            if (sx<0||sy<0||sx>=l.width||sy>=l.height) continue;
            const int8_t *s=src+(sy*l.width+sx)*l.inputs,*w=filter+(ky*l.kernel+kx)*l.inputs;
            for (int c=0;c<l.inputs;++c) acc+=int32_t(s[c])*int32_t(w[c]);
        }
        const int v=requant(acc,l.multiplier[o],l.shift[o]);
        *dst++=int8_t((std::min)(127,(std::max)(l.rectify ? 0 : -128,v)));
    }
}
#endif

road_model::Detections boxes(const int8_t *head,float scene,int cutoff) {
    constexpr int width=20,height=12,cells=width*height;
    road_model::Detections found;
    // One score lookup per possible head output; ordering and suppression use the exact score.
    const float gain=0.4f+0.6f*road_model::sigmoid(scene);
    const float minScore=cutoff/100.f;
    // Small, lower-road boxes can receive up to 2.3 times their original score.
    // This bound permits early rejection without changing the top eight neural candidates.
    const float minNeuralScore=minScore/2.3f;
    uint8_t indices[cells]; int count=0;
    for (int i=0;i<cells;++i) {
        if (kHeat[uint8_t(int(head[i*8])+128)]*gain>=minNeuralScore) indices[count++]=uint8_t(i);
    }
    std::sort(indices,indices+count,[head](uint8_t a,uint8_t b) {
        return head[a*8]!=head[b*8] ? head[a*8]>head[b*8] : a<b;
    });
    for (int k=0;k<count && found.count<road_model::kMaximumBoxes;++k) {
        const int i=indices[k];const int8_t *p=head+i*8;
        const float cx=(i%width+.5f+road_model::clamp(p[1]*kHeadScale,-2,2))/width;
        const float cy=(i/width+.5f+road_model::clamp(p[2]*kHeadScale,-2,2))/height;
        const float rx=kRadius[uint8_t(int(p[3])+128)]/width,ry=kRadius[uint8_t(int(p[4])+128)]/height;
        road_model::Box box{road_model::clamp(cx-rx,0,1),road_model::clamp(cy-ry,0,1),
                            road_model::clamp(cx+rx,0,1),road_model::clamp(cy+ry,0,1),
                            kHeat[uint8_t(int(p[0])+128)]*gain};
        if (box.right<=box.left || box.bottom<=box.top) continue;
        bool duplicate=false;
        for (int j=0;j<found.count;++j) if (road_model::overlap(found.boxes[j],box)>.35f) { duplicate=true;break; }
        if (!duplicate) found.boxes[found.count++]=box;
    }
    for (int i=0; i<found.count; ++i) {
        auto &box=found.boxes[i];
        const float widthFactor=road_model::clamp((.32f-(box.right-box.left))/.22f,0,1);
        const float rowFactor=road_model::clamp(((box.top+box.bottom)*.5f-.48f)/.22f,0,1);
        box.confidence=(std::min)(.995f,box.confidence*(1.f+1.3f*widthFactor*rowFactor));
    }
    // Stable ordering keeps ties deterministic across desktop and device builds.
    for (int i=1; i<found.count; ++i) {
        const auto box=found.boxes[i]; int j=i;
        while (j>0 && found.boxes[j-1].confidence<box.confidence) {
            found.boxes[j]=found.boxes[j-1]; --j;
        }
        found.boxes[j]=box;
    }
    while (found.count && found.boxes[found.count-1].confidence<minScore) --found.count;
    return found;
}
}  // namespace

size_t scratchBytes() {
    size_t maximum=16;
#if ROAD_NN_ESP32S3
    for (const Layer &l : kLayers) {
        ConvArgs c(l);
        const int bytes=road_nn_conv_scratch_size(&c.input,&c.filter,&c.output,&c.params);
        if (bytes>0) maximum=(std::max)(maximum,static_cast<size_t>(bytes));
    }
#endif
    return maximum;
}
int defaultScore() { return kFastScore; }

road_model::Detections detect(Workspace &w,void *scratch,const uint8_t *pixels,int width,int height,int threshold) {
    if (!pixels || !scratch || width<1 || height<1) return {};
#if ROAD_NN_ESP32S3
    road_nn_set_conv_scratch(scratch);
#endif
    prepare(pixels,width,height,w.b);
    convolution(kLayers[0],w.b,w.a);convolution(kLayers[1],w.a,w.skip);
    convolution(kLayers[2],w.skip,w.a);convolution(kLayers[3],w.a,w.b);
    float scene=kSceneBias;
    for (int c=0;c<24;++c) {
        int sum=0;for (int j=0;j<10*6;++j) sum+=w.b[j*24+c];
        scene+=sum*kScene[c];
    }
    for (int y=0;y<12;++y) for (int x=0;x<20;++x) {
        const int loc=y*20+x;
        std::memcpy(w.a+loc*40,w.skip+loc*16,16);
        std::memcpy(w.a+loc*40+16,w.b+((y/2)*10+x/2)*24,24);
    }
    convolution(kLayers[4],w.a,w.b);convolution(kLayers[5],w.b,w.a);convolution(kLayers[6],w.a,w.b);
    return boxes(w.b,scene,threshold);
}
}  // namespace fast_road
