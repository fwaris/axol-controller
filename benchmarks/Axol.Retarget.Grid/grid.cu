#include <memory>
#include "kernels.cu"
// One row per vertical correction and elbow seed. Device-side construction
// keeps all candidate poses and seeds off the host until refinement finishes.
__global__ void expand_grid(const double *request, double *rows, int count, double dz) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= count) return;
    const double offsets[] = {0., -.35, .35, -.7, .7};
    double *r = rows + i * 28;
    for (int j = 0; j < 28; ++j) r[j] = request[j];
    r[2] += (i / 5) * dz;
    r[9] = fmin(r[23], fmax(r[16], r[9] + offsets[i % 5]));
}

extern "C" __declspec(dllexport) int grid_run(const Joint *model, int links,
        const double *request, int levels, double dz, double *result) {
    if (levels < 1 || levels > 128 || links < 1) return cudaErrorInvalidValue;
    Session *ptr = nullptr;
    int err = fsik_init(&ptr, model, links, 7);
    std::unique_ptr<Session> cleanup(ptr);
    if (err) return err;
    int count = levels * 5;
    err = reserve(&ptr->in, &ptr->input, 28 * (count+1));
    if (err) return err;
    err = reserve(&ptr->out, &ptr->output, 10 * count);
    if (err) return err;
    CHECK(cudaMemcpy(ptr->in, request, 28*sizeof(double), cudaMemcpyHostToDevice));
    auto rows = ptr->in+28;
    expand_grid<<<(count+31)/32,32>>>(ptr->in, rows, count, dz);
    CHECK(cudaGetLastError());
    refine_jobs<<<(count+31)/32,32>>>(ptr->model,links,7,rows,count,ptr->out,false,
                                      .0002,3.141592653589793/1800.,.2,.1,100);
    CHECK(cudaGetLastError());
    CHECK(cudaMemcpy(result,ptr->out,count*10*sizeof(double),cudaMemcpyDeviceToHost));
    return 0;
}