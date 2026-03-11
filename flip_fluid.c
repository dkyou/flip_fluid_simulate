#include <SDL2/SDL.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

// 宏定义
#define U_FIELD 0
#define V_FIELD 1
#define FLUID_CELL 0
#define AIR_CELL 1
#define SOLID_CELL 2
#define MAX_PARTICLES 100000  // 最大粒子数（可根据需求调整）

// 工具函数：数值钳位
static float clamp(float x, float min, float max) {
    if (x < min) return min;
    else if (x > max) return max;
    else return x;
}

// 场景配置结构体（对应JS的scene对象）
typedef struct {
    float gravity;
    float dt;
    float flipRatio;
    int numPressureIters;
    int numParticleIters;
    int frameNr;
    float overRelaxation;
    int compensateDrift;
    int separateParticles;
    float obstacleX;
    float obstacleY;
    float obstacleRadius;
    int paused;
    int showObstacle;
    float obstacleVelX;
    float obstacleVelY;
    int showParticles;
    int showGrid;
} Scene;

// FLIP流体核心结构体（对应JS的FlipFluid类）
typedef struct {
    // 流体网格参数
    float density;
    int fNumX;
    int fNumY;
    float h;
    float fInvSpacing;
    int fNumCells;

    // 速度场/压力场/源项数组
    float* u;
    float* v;
    float* du;
    float* dv;
    float* prevU;
    float* prevV;
    float* p;
    float* s;
    int* cellType;
    float* cellColor;

    // 粒子参数
    int maxParticles;
    int numParticles;
    float* particlePos;    // 2 * maxParticles (x,y)
    float* particleColor;  // 3 * maxParticles (r,g,b)
    float* particleVel;    // 2 * maxParticles (vx,vy)
    float* particleDensity;
    float particleRestDensity;
    float particleRadius;
    float pInvSpacing;
    int pNumX;
    int pNumY;
    int pNumCells;
    int* numCellParticles;
    int* firstCellParticle;
    int* cellParticleIds;
} FlipFluid;

// 初始化FlipFluid结构体
FlipFluid* flip_fluid_create(float density, float width, float height, 
                            float spacing, float particleRadius, int maxParticles) {
    FlipFluid* fluid = (FlipFluid*)malloc(sizeof(FlipFluid));
    if (!fluid) return NULL;

    // 初始化流体网格参数
    fluid->density = density;
    fluid->fNumX = (int)floor(width / spacing) + 1;
    fluid->fNumY = (int)floor(height / spacing) + 1;
    fluid->h = fmaxf(width / fluid->fNumX, height / fluid->fNumY);
    fluid->fInvSpacing = 1.0f / fluid->h;
    fluid->fNumCells = fluid->fNumX * fluid->fNumY;

    // 分配网格相关数组内存
    fluid->u = (float*)calloc(fluid->fNumCells, sizeof(float));
    fluid->v = (float*)calloc(fluid->fNumCells, sizeof(float));
    fluid->du = (float*)calloc(fluid->fNumCells, sizeof(float));
    fluid->dv = (float*)calloc(fluid->fNumCells, sizeof(float));
    fluid->prevU = (float*)calloc(fluid->fNumCells, sizeof(float));
    fluid->prevV = (float*)calloc(fluid->fNumCells, sizeof(float));
    fluid->p = (float*)calloc(fluid->fNumCells, sizeof(float));
    fluid->s = (float*)calloc(fluid->fNumCells, sizeof(float));
    fluid->cellType = (int*)calloc(fluid->fNumCells, sizeof(int));
    fluid->cellColor = (float*)calloc(3 * fluid->fNumCells, sizeof(float));

    // 初始化粒子参数
    fluid->maxParticles = maxParticles;
    fluid->numParticles = 0;
    fluid->particlePos = (float*)calloc(2 * maxParticles, sizeof(float));
    fluid->particleColor = (float*)calloc(3 * maxParticles, sizeof(float));
    fluid->particleVel = (float*)calloc(2 * maxParticles, sizeof(float));
    // 初始化粒子颜色（蓝色）
    for (int i = 0; i < maxParticles; i++) {
        fluid->particleColor[3 * i + 2] = 1.0f;
    }
    fluid->particleDensity = (float*)calloc(fluid->fNumCells, sizeof(float));
    fluid->particleRestDensity = 0.0f;
    fluid->particleRadius = particleRadius;
    fluid->pInvSpacing = 1.0f / (2.2f * particleRadius);
    fluid->pNumX = (int)floor(width * fluid->pInvSpacing) + 1;
    fluid->pNumY = (int)floor(height * fluid->pInvSpacing) + 1;
    fluid->pNumCells = fluid->pNumX * fluid->pNumY;

    // 粒子网格相关数组
    fluid->numCellParticles = (int*)calloc(fluid->pNumCells, sizeof(int));
    fluid->firstCellParticle = (int*)calloc(fluid->pNumCells + 1, sizeof(int));
    fluid->cellParticleIds = (int*)calloc(maxParticles, sizeof(int));

    // 初始化固体边界（示例：四周为固体）
    for (int i = 0; i < fluid->fNumX; i++) {
        for (int j = 0; j < fluid->fNumY; j++) {
            int cellNr = i * fluid->fNumY + j;
            if (i == 0 || i == fluid->fNumX - 1 || j == 0 || j == fluid->fNumY - 1) {
                fluid->cellType[cellNr] = SOLID_CELL;
                fluid->s[cellNr] = 0.0f;
            } else {
                fluid->cellType[cellNr] = AIR_CELL;
                fluid->s[cellNr] = 1.0f;
            }
        }
    }

    // 生成初始流体粒子（中心矩形区域）
    float startX = width * 0.3f;
    float startY = height * 0.3f;
    float endX = width * 0.7f;
    float endY = height * 0.7f;
    float step = particleRadius * 1.2f;
    for (float x = startX; x < endX; x += step) {
        for (float y = startY; y < endY; y += step) {
            if (fluid->numParticles >= maxParticles) break;
            int idx = fluid->numParticles;
            fluid->particlePos[2 * idx] = x;
            fluid->particlePos[2 * idx + 1] = y;
            fluid->particleVel[2 * idx] = 0.0f;
            fluid->particleVel[2 * idx + 1] = 0.0f;
            fluid->numParticles++;
        }
    }

    return fluid;
}

// 释放FlipFluid内存
void flip_fluid_destroy(FlipFluid* fluid) {
    if (!fluid) return;

    free(fluid->u);
    free(fluid->v);
    free(fluid->du);
    free(fluid->dv);
    free(fluid->prevU);
    free(fluid->prevV);
    free(fluid->p);
    free(fluid->s);
    free(fluid->cellType);
    free(fluid->cellColor);
    free(fluid->particlePos);
    free(fluid->particleColor);
    free(fluid->particleVel);
    free(fluid->particleDensity);
    free(fluid->numCellParticles);
    free(fluid->firstCellParticle);
    free(fluid->cellParticleIds);
    free(fluid);
}

// 积分粒子位置/速度（对应JS的integrateParticles）
void flip_fluid_integrate_particles(FlipFluid* fluid, float dt, float gravity) {
    for (int i = 0; i < fluid->numParticles; i++) {
        fluid->particleVel[2 * i + 1] += dt * gravity;
        fluid->particlePos[2 * i] += fluid->particleVel[2 * i] * dt;
        fluid->particlePos[2 * i + 1] += fluid->particleVel[2 * i + 1] * dt;
    }
}

// 粒子分离（防止重叠，对应JS的pushParticlesApart）
void flip_fluid_push_particles_apart(FlipFluid* fluid, int numIters) {
    float colorDiffusionCoeff = 0.001f;

    // 统计每个粒子网格单元的粒子数
    memset(fluid->numCellParticles, 0, fluid->pNumCells * sizeof(int));
    for (int i = 0; i < fluid->numParticles; i++) {
        float x = fluid->particlePos[2 * i];
        float y = fluid->particlePos[2 * i + 1];
        int xi = (int)clamp(floor(x * fluid->pInvSpacing), 0, fluid->pNumX - 1);
        int yi = (int)clamp(floor(y * fluid->pInvSpacing), 0, fluid->pNumY - 1);
        int cellNr = xi * fluid->pNumY + yi;
        fluid->numCellParticles[cellNr]++;
    }

    // 计算前缀和
    int first = 0;
    for (int i = 0; i < fluid->pNumCells; i++) {
        first += fluid->numCellParticles[i];
        fluid->firstCellParticle[i] = first;
    }
    fluid->firstCellParticle[fluid->pNumCells] = first;

    // 将粒子ID填充到网格单元
    for (int i = 0; i < fluid->numParticles; i++) {
        float x = fluid->particlePos[2 * i];
        float y = fluid->particlePos[2 * i + 1];
        int xi = (int)clamp(floor(x * fluid->pInvSpacing), 0, fluid->pNumX - 1);
        int yi = (int)clamp(floor(y * fluid->pInvSpacing), 0, fluid->pNumY - 1);
        int cellNr = xi * fluid->pNumY + yi;
        fluid->firstCellParticle[cellNr]--;
        fluid->cellParticleIds[fluid->firstCellParticle[cellNr]] = i;
    }

    // 迭代分离粒子
    float minDist = 2.0f * fluid->particleRadius;
    float minDist2 = minDist * minDist;
    for (int iter = 0; iter < numIters; iter++) {
        for (int i = 0; i < fluid->numParticles; i++) {
            float px = fluid->particlePos[2 * i];
            float py = fluid->particlePos[2 * i + 1];
            int pxi = (int)floor(px * fluid->pInvSpacing);
            int pyi = (int)floor(py * fluid->pInvSpacing);
            int x0 = fmaxf(pxi - 1, 0);
            int y0 = fmaxf(pyi - 1, 0);
            int x1 = fminf(pxi + 1, fluid->pNumX - 1);
            int y1 = fminf(pyi + 1, fluid->pNumY - 1);

            for (int xi = x0; xi <= x1; xi++) {
                for (int yi = y0; yi <= y1; yi++) {
                    int cellNr = xi * fluid->pNumY + yi;
                    int first = fluid->firstCellParticle[cellNr];
                    int last = fluid->firstCellParticle[cellNr + 1];
                    for (int j = first; j < last; j++) {
                        int id = fluid->cellParticleIds[j];
                        if (id == i) continue;

                        float qx = fluid->particlePos[2 * id];
                        float qy = fluid->particlePos[2 * id + 1];
                        float dx = qx - px;
                        float dy = qy - py;
                        float d2 = dx * dx + dy * dy;
                        if (d2 > minDist2 || d2 == 0.0f) continue;

                        float d = sqrtf(d2);
                        float s = 0.5f * (minDist - d) / d;
                        dx *= s;
                        dy *= s;
                        fluid->particlePos[2 * i] -= dx;
                        fluid->particlePos[2 * i + 1] -= dy;
                        fluid->particlePos[2 * id] += dx;
                        fluid->particlePos[2 * id + 1] += dy;

                        // 颜色扩散
                        for (int k = 0; k < 3; k++) {
                            float color0 = fluid->particleColor[3 * i + k];
                            float color1 = fluid->particleColor[3 * id + k];
                            float color = (color0 + color1) * 0.5f;
                            fluid->particleColor[3 * i + k] = color0 + (color - color0) * colorDiffusionCoeff;
                            fluid->particleColor[3 * id + k] = color1 + (color - color1) * colorDiffusionCoeff;
                        }
                    }
                }
            }
        }
    }
}

// 粒子碰撞检测（边界+障碍物，对应JS的handleParticleCollisions）
void flip_fluid_handle_particle_collisions(FlipFluid* fluid, float obstacleX, float obstacleY, 
                                          float obstacleRadius, float obstacleVelX, float obstacleVelY) {
    float h = 1.0f / fluid->fInvSpacing;
    float r = fluid->particleRadius;
    float or = obstacleRadius;
    float minDist = or + r;
    float minDist2 = minDist * minDist;

    float minX = h + r;
    float maxX = (fluid->fNumX - 1) * h - r;
    float minY = h + r;
    float maxY = (fluid->fNumY - 1) * h - r;

    for (int i = 0; i < fluid->numParticles; i++) {
        float x = fluid->particlePos[2 * i];
        float y = fluid->particlePos[2 * i + 1];

        // 障碍物碰撞
        float dx = x - obstacleX;
        float dy = y - obstacleY;
        float d2 = dx * dx + dy * dy;
        if (d2 < minDist2) {
            fluid->particleVel[2 * i] = obstacleVelX;
            fluid->particleVel[2 * i + 1] = obstacleVelY;
        }

        // 边界碰撞
        if (x < minX) {
            x = minX;
            fluid->particleVel[2 * i] = 0.0f;
        }
        if (x > maxX) {
            x = maxX;
            fluid->particleVel[2 * i] = 0.0f;
        }
        if (y < minY) {
            y = minY;
            fluid->particleVel[2 * i + 1] = 0.0f;
        }
        if (y > maxY) {
            y = maxY;
            fluid->particleVel[2 * i + 1] = 0.0f;
        }

        fluid->particlePos[2 * i] = x;
        fluid->particlePos[2 * i + 1] = y;
    }
}

// 更新粒子密度（对应JS的updateParticleDensity）
void flip_fluid_update_particle_density(FlipFluid* fluid) {
    int n = fluid->fNumY;
    float h = fluid->h;
    float h1 = fluid->fInvSpacing;
    float h2 = 0.5f * h;

    memset(fluid->particleDensity, 0, fluid->fNumCells * sizeof(float));

    for (int i = 0; i < fluid->numParticles; i++) {
        float x = fluid->particlePos[2 * i];
        float y = fluid->particlePos[2 * i + 1];
        x = clamp(x, h, (fluid->fNumX - 1) * h);
        y = clamp(y, h, (fluid->fNumY - 1) * h);

        int x0 = (int)floor((x - h2) * h1);
        float tx = ((x - h2) - x0 * h) * h1;
        int x1 = (int)fminf(x0 + 1, fluid->fNumX - 2);

        int y0 = (int)floor((y - h2) * h1);
        float ty = ((y - h2) - y0 * h) * h1;
        int y1 = (int)fminf(y0 + 1, fluid->fNumY - 2);

        float sx = 1.0f - tx;
        float sy = 1.0f - ty;

        if (x0 < fluid->fNumX && y0 < fluid->fNumY) 
            fluid->particleDensity[x0 * n + y0] += sx * sy;
        if (x1 < fluid->fNumX && y0 < fluid->fNumY) 
            fluid->particleDensity[x1 * n + y0] += tx * sy;
        if (x1 < fluid->fNumX && y1 < fluid->fNumY) 
            fluid->particleDensity[x1 * n + y1] += tx * ty;
        if (x0 < fluid->fNumX && y1 < fluid->fNumY) 
            fluid->particleDensity[x0 * n + y1] += sx * ty;
    }

    // 初始化静止密度
    if (fluid->particleRestDensity == 0.0f) {
        float sum = 0.0f;
        int numFluidCells = 0;
        for (int i = 0; i < fluid->fNumCells; i++) {
            if (fluid->cellType[i] == FLUID_CELL) {
                sum += fluid->particleDensity[i];
                numFluidCells++;
            }
        }
        if (numFluidCells > 0) {
            fluid->particleRestDensity = sum / numFluidCells;
        }
    }
}

// 速度场/粒子速度传递（对应JS的transferVelocities）
void flip_fluid_transfer_velocities(FlipFluid* fluid, int toGrid, float flipRatio) {
    int n = fluid->fNumY;
    float h = fluid->h;
    float h1 = fluid->fInvSpacing;
    float h2 = 0.5f * h;

    if (toGrid) {
        // 保存当前速度场
        memcpy(fluid->prevU, fluid->u, fluid->fNumCells * sizeof(float));
        memcpy(fluid->prevV, fluid->v, fluid->fNumCells * sizeof(float));

        // 重置增量速度场
        memset(fluid->du, 0, fluid->fNumCells * sizeof(float));
        memset(fluid->dv, 0, fluid->fNumCells * sizeof(float));
        memset(fluid->u, 0, fluid->fNumCells * sizeof(float));
        memset(fluid->v, 0, fluid->fNumCells * sizeof(float));

        // 初始化单元格类型
        for (int i = 0; i < fluid->fNumCells; i++) {
            fluid->cellType[i] = (fluid->s[i] == 0.0f) ? SOLID_CELL : AIR_CELL;
        }

        // 标记流体单元格
        for (int i = 0; i < fluid->numParticles; i++) {
            float x = fluid->particlePos[2 * i];
            float y = fluid->particlePos[2 * i + 1];
            int xi = (int)clamp(floor(x * h1), 0, fluid->fNumX - 1);
            int yi = (int)clamp(floor(y * h1), 0, fluid->fNumY - 1);
            int cellNr = xi * n + yi;
            if (fluid->cellType[cellNr] == AIR_CELL) {
                fluid->cellType[cellNr] = FLUID_CELL;
            }
        }
    }

    // 处理U/V两个速度分量
    for (int component = 0; component < 2; component++) {
        float dx = (component == 0) ? 0.0f : h2;
        float dy = (component == 0) ? h2 : 0.0f;

        float* f = (component == 0) ? fluid->u : fluid->v;
        float* prevF = (component == 0) ? fluid->prevU : fluid->prevV;
        float* d = (component == 0) ? fluid->du : fluid->dv;

        for (int i = 0; i < fluid->numParticles; i++) {
            float x = fluid->particlePos[2 * i];
            float y = fluid->particlePos[2 * i + 1];
            x = clamp(x, h, (fluid->fNumX - 1) * h);
            y = clamp(y, h, (fluid->fNumY - 1) * h);

            int x0 = (int)fminf(floor((x - dx) * h1), fluid->fNumX - 2);
            float tx = ((x - dx) - x0 * h) * h1;
            int x1 = (int)fminf(x0 + 1, fluid->fNumX - 2);

            int y0 = (int)fminf(floor((y - dy) * h1), fluid->fNumY - 2);
            float ty = ((y - dy) - y0 * h) * h1;
            int y1 = (int)fminf(y0 + 1, fluid->fNumY - 2);

            float sx = 1.0f - tx;
            float sy = 1.0f - ty;

            float d0 = sx * sy;
            float d1 = tx * sy;
            float d2 = tx * ty;
            float d3 = sx * ty;

            int nr0 = x0 * n + y0;
            int nr1 = x1 * n + y0;
            int nr2 = x1 * n + y1;
            int nr3 = x0 * n + y1;

            if (toGrid) {
                // 粒子速度 -> 网格速度
                float pv = fluid->particleVel[2 * i + component];
                f[nr0] += pv * d0; d[nr0] += d0;
                f[nr1] += pv * d1; d[nr1] += d1;
                f[nr2] += pv * d2; d[nr2] += d2;
                f[nr3] += pv * d3; d[nr3] += d3;
            } else {
                // 网格速度 -> 粒子速度（PIC/FLIP混合）
                int offset = (component == 0) ? n : 1;
                float valid0 = (fluid->cellType[nr0] != AIR_CELL || fluid->cellType[nr0 - offset] != AIR_CELL) ? 1.0f : 0.0f;
                float valid1 = (fluid->cellType[nr1] != AIR_CELL || fluid->cellType[nr1 - offset] != AIR_CELL) ? 1.0f : 0.0f;
                float valid2 = (fluid->cellType[nr2] != AIR_CELL || fluid->cellType[nr2 - offset] != AIR_CELL) ? 1.0f : 0.0f;
                float valid3 = (fluid->cellType[nr3] != AIR_CELL || fluid->cellType[nr3 - offset] != AIR_CELL) ? 1.0f : 0.0f;

                float v = fluid->particleVel[2 * i + component];
                float denom = valid0 * d0 + valid1 * d1 + valid2 * d2 + valid3 * d3;

                if (denom > 0.0f) {
                    // PIC速度
                    float picV = (valid0 * d0 * f[nr0] + valid1 * d1 * f[nr1] + 
                                 valid2 * d2 * f[nr2] + valid3 * d3 * f[nr3]) / denom;
                    // FLIP修正量
                    float corr = (valid0 * d0 * (f[nr0] - prevF[nr0]) + 
                                 valid1 * d1 * (f[nr1] - prevF[nr1]) + 
                                 valid2 * d2 * (f[nr2] - prevF[nr2]) + 
                                 valid3 * d3 * (f[nr3] - prevF[nr3])) / denom;
                    float flipV = v + corr;

                    // 混合PIC/FLIP
                    fluid->particleVel[2 * i + component] = (1.0f - flipRatio) * picV + flipRatio * flipV;
                }
            }
        }

        if (toGrid) {
            // 归一化网格速度
            for (int i = 0; i < fluid->fNumCells; i++) {
                if (d[i] > 0.0f) {
                    f[i] /= d[i];
                }
            }

            // 恢复固体单元格速度
            for (int i = 0; i < fluid->fNumX; i++) {
                for (int j = 0; j < fluid->fNumY; j++) {
                    int cellNr = i * n + j;
                    int solid = (fluid->cellType[cellNr] == SOLID_CELL);
                    if (solid || (i > 0 && fluid->cellType[(i-1)*n + j] == SOLID_CELL)) {
                        fluid->u[cellNr] = fluid->prevU[cellNr];
                    }
                    if (solid || (j > 0 && fluid->cellType[i*n + (j-1)] == SOLID_CELL)) {
                        fluid->v[cellNr] = fluid->prevV[cellNr];
                    }
                }
            }
        }
    }
}

// 不可压缩性求解（压力投影，对应JS的solveIncompressibility）
void flip_fluid_solve_incompressibility(FlipFluid* fluid, int numIters, float dt, 
                                       float overRelaxation, int compensateDrift) {
    memset(fluid->p, 0, fluid->fNumCells * sizeof(float));
    memcpy(fluid->prevU, fluid->u, fluid->fNumCells * sizeof(float));
    memcpy(fluid->prevV, fluid->v, fluid->fNumCells * sizeof(float));

    int n = fluid->fNumY;
    float cp = fluid->density * fluid->h / dt;

    for (int iter = 0; iter < numIters; iter++) {
        for (int i = 1; i < fluid->fNumX - 1; i++) {
            for (int j = 1; j < fluid->fNumY - 1; j++) {
                int cellNr = i * n + j;
                if (fluid->cellType[cellNr] != FLUID_CELL) continue;

                int left = (i-1)*n + j;
                int right = (i+1)*n + j;
                int bottom = i*n + (j-1);
                int top = i*n + (j+1);

                float sx0 = fluid->s[left];
                float sx1 = fluid->s[right];
                float sy0 = fluid->s[bottom];
                float sy1 = fluid->s[top];
                float s = sx0 + sx1 + sy0 + sy1;
                if (s == 0.0f) continue;

                // 计算速度散度
                float div = fluid->u[right] - fluid->u[cellNr] + 
                           fluid->v[top] - fluid->v[cellNr];

                // 漂移补偿
                if (fluid->particleRestDensity > 0.0f && compensateDrift) {
                    float k = 1.0f;
                    float compression = fluid->particleDensity[cellNr] - fluid->particleRestDensity;
                    if (compression > 0.0f) {
                        div -= k * compression;
                    }
                }

                // 更新压力
                float p = -div / s;
                p *= overRelaxation;
                fluid->p[cellNr] += cp * p;

                // 更新速度场
                fluid->u[cellNr] -= sx0 * p;
                fluid->u[right] += sx1 * p;
                fluid->v[cellNr] -= sy0 * p;
                fluid->v[top] += sy1 * p;
            }
        }
    }
}

// 设置科学配色（对应JS的setSciColor）
void flip_fluid_set_sci_color(FlipFluid* fluid, int cellNr, float val, float minVal, float maxVal) {
    val = fminf(fmaxf(val, minVal), maxVal - 0.0001f);
    float d = maxVal - minVal;
    val = (d == 0.0f) ? 0.5f : (val - minVal) / d;
    float m = 0.25f;
    int num = (int)floor(val / m);
    float s = (val - num * m) / m;
    float r, g, b;

    switch (num) {
        case 0: r = 0.0f; g = s; b = 1.0f; break;
        case 1: r = 0.0f; g = 1.0f; b = 1.0f - s; break;
        case 2: r = s; g = 1.0f; b = 0.0f; break;
        case 3: r = 1.0f; g = 1.0f - s; b = 0.0f; break;
        default: r = 1.0f; g = 1.0f; b = 1.0f; break;
    }

    fluid->cellColor[3 * cellNr] = r;
    fluid->cellColor[3 * cellNr + 1] = g;
    fluid->cellColor[3 * cellNr + 2] = b;
}

// 更新单元格颜色（对应JS的updateCellColors）
void flip_fluid_update_cell_colors(FlipFluid* fluid) {
    memset(fluid->cellColor, 0, 3 * fluid->fNumCells * sizeof(float));

    for (int i = 0; i < fluid->fNumCells; i++) {
        if (fluid->cellType[i] == SOLID_CELL) {
            fluid->cellColor[3*i] = 0.5f;
            fluid->cellColor[3*i + 1] = 0.5f;
            fluid->cellColor[3*i + 2] = 0.5f;
        } else if (fluid->cellType[i] == FLUID_CELL) {
            float d = fluid->particleDensity[i];
            if (fluid->particleRestDensity > 0.0f) {
                d /= fluid->particleRestDensity;
            }
            flip_fluid_set_sci_color(fluid, i, d, 0.0f, 2.0f);
        }
    }
}

// 更新粒子颜色（对应JS的updateParticleColors）
void flip_fluid_update_particle_colors(FlipFluid* fluid) {
    float h1 = fluid->fInvSpacing;
    for (int i = 0; i < fluid->numParticles; i++) {
        float s = 0.01f;
        fluid->particleColor[3*i] = clamp(fluid->particleColor[3*i] - s, 0.0f, 1.0f);
        fluid->particleColor[3*i+1] = clamp(fluid->particleColor[3*i+1] - s, 0.0f, 1.0f);
        fluid->particleColor[3*i+2] = clamp(fluid->particleColor[3*i+2] + s, 0.0f, 1.0f);

        float x = fluid->particlePos[2*i];
        float y = fluid->particlePos[2*i+1];
        int xi = (int)clamp(floor(x * h1), 1, fluid->fNumX - 1);
        int yi = (int)clamp(floor(y * h1), 1, fluid->fNumY - 1);
        int cellNr = xi * fluid->fNumY + yi;

        float d0 = fluid->particleRestDensity;
        if (d0 > 0.0f) {
            float relDensity = fluid->particleDensity[cellNr] / d0;
            if (relDensity < 0.7f) {
                s = 0.8f;
                fluid->particleColor[3*i] = s;
                fluid->particleColor[3*i+1] = s;
                fluid->particleColor[3*i+2] = 1.0f;
            }
        }
    }
}

// 核心模拟函数（对应JS的simulate）
void flip_fluid_simulate(FlipFluid* fluid, float dt, float gravity, float flipRatio,
                        int numPressureIters, int numParticleIters, float overRelaxation,
                        int compensateDrift, int separateParticles,
                        float obstacleX, float obstacleY, float obstacleRadius,
                        float obstacleVelX, float obstacleVelY) {
    int numSubSteps = 1;
    float sdt = dt / numSubSteps;

    for (int step = 0; step < numSubSteps; step++) {
        flip_fluid_integrate_particles(fluid, sdt, gravity);
        if (separateParticles) {
            flip_fluid_push_particles_apart(fluid, numParticleIters);
        }
        flip_fluid_handle_particle_collisions(fluid, obstacleX, obstacleY, obstacleRadius,
                                             obstacleVelX, obstacleVelY);
        flip_fluid_transfer_velocities(fluid, 1, flipRatio);
        flip_fluid_update_particle_density(fluid);
        flip_fluid_solve_incompressibility(fluid, numPressureIters, sdt, overRelaxation, compensateDrift);
        flip_fluid_transfer_velocities(fluid, 0, flipRatio);
    }

    flip_fluid_update_particle_colors(fluid);
    flip_fluid_update_cell_colors(fluid);
}

// 绘制网格（SDL）
void draw_grid(SDL_Renderer* renderer, FlipFluid* fluid, float cScale) {
    for (int i = 0; i < fluid->fNumX; i++) {
        for (int j = 0; j < fluid->fNumY; j++) {
            int cellNr = i * fluid->fNumY + j;
            if (fluid->cellType[cellNr] == AIR_CELL) continue;

            // 计算屏幕坐标
            float x = i * fluid->h * cScale;
            float y = (fluid->fNumY - j - 1) * fluid->h * cScale;  // SDL坐标系Y轴向下
            float w = fluid->h * cScale;
            float h = fluid->h * cScale;

            // 设置颜色
            float r = fluid->cellColor[3*cellNr];
            float g = fluid->cellColor[3*cellNr + 1];
            float b = fluid->cellColor[3*cellNr + 2];
            SDL_SetRenderDrawColor(renderer, (Uint8)(r*255), (Uint8)(g*255), (Uint8)(b*255), 255);

            // 绘制矩形
            SDL_Rect rect = { (int)x, (int)y, (int)w, (int)h };
            SDL_RenderFillRect(renderer, &rect);
        }
    }
}

// 绘制粒子（SDL）
void draw_particles(SDL_Renderer* renderer, FlipFluid* fluid, float cScale) {
    for (int i = 0; i < fluid->numParticles; i++) {
        float x = fluid->particlePos[2*i] * cScale;
        float y = (fluid->fNumY * fluid->h - fluid->particlePos[2*i+1]) * cScale;  // 转换SDL坐标系
        float r = fluid->particleRadius * cScale;

        // 设置粒子颜色
        float pr = fluid->particleColor[3*i];
        float pg = fluid->particleColor[3*i+1];
        float pb = fluid->particleColor[3*i+2];
        SDL_SetRenderDrawColor(renderer, (Uint8)(pr*255), (Uint8)(pg*255), (Uint8)(pb*255), 255);

        // 绘制圆形粒子（简化为正方形，也可实现圆形绘制）
        SDL_Rect rect = { (int)(x - r), (int)(y - r), (int)(2*r), (int)(2*r) };
        SDL_RenderFillRect(renderer, &rect);
    }
}

// 绘制障碍物（SDL）
void draw_obstacle(SDL_Renderer* renderer, Scene* scene, float cScale) {
    float x = scene->obstacleX * cScale;
    float y = (3.0f - scene->obstacleY) * cScale;  // 模拟高度3.0（对应JS的simHeight）
    float r = scene->obstacleRadius * cScale;

    SDL_SetRenderDrawColor(renderer, 255, 0, 0, 255);
    for (int dx = -r; dx <= r; dx++) {
        for (int dy = -r; dy <= r; dy++) {
            if (dx*dx + dy*dy <= r*r) {
                SDL_RenderDrawPoint(renderer, (int)(x + dx), (int)(y + dy));
            }
        }
    }
}

int main(int argc, char* argv[]) {
    // SDL初始化
    if (SDL_Init(SDL_INIT_VIDEO) < 0) {
        fprintf(stderr, "SDL初始化失败: %s\n", SDL_GetError());
        return 1;
    }

    // 窗口参数
    int windowWidth = 1200;
    int windowHeight = 800;
    SDL_Window* window = SDL_CreateWindow(
        "FLIP Fluid Simulation (C/SDL2)",
        SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
        windowWidth, windowHeight,
        SDL_WINDOW_SHOWN
    );
    if (!window) {
        fprintf(stderr, "窗口创建失败: %s\n", SDL_GetError());
        SDL_Quit();
        return 1;
    }

    SDL_Renderer* renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_ACCELERATED);
    if (!renderer) {
        fprintf(stderr, "渲染器创建失败: %s\n", SDL_GetError());
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }

    // 初始化场景
    Scene scene = {
        .gravity = -9.81f,
        .dt = 1.0f / 120.0f,
        .flipRatio = 0.9f,
        .numPressureIters = 100,
        .numParticleIters = 2,
        .frameNr = 0,
        .overRelaxation = 1.9f,
        .compensateDrift = 1,
        .separateParticles = 1,
        .obstacleX = 1.5f,
        .obstacleY = 1.0f,
        .obstacleRadius = 0.15f,
        .paused = 0,
        .showObstacle = 1,
        .obstacleVelX = 0.0f,
        .obstacleVelY = 0.0f,
        .showParticles = 1,
        .showGrid = 0
    };

    // 初始化FLIP流体
    float simHeight = 3.0f;
    float cScale = windowHeight / simHeight;
    float simWidth = windowWidth / cScale;
    FlipFluid* fluid = flip_fluid_create(
        1000.0f,    // 流体密度
        simWidth,   // 模拟宽度
        simHeight,  // 模拟高度
        0.05f,      // 网格间距
        0.02f,      // 粒子半径
        MAX_PARTICLES  // 最大粒子数
    );
    if (!fluid) {
        fprintf(stderr, "流体初始化失败\n");
        SDL_DestroyRenderer(renderer);
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }

    // 主循环
    int running = 1;
    SDL_Event event;
    while (running) {
        // 事件处理
        while (SDL_PollEvent(&event)) {
            if (event.type == SDL_QUIT) {
                running = 0;
            } else if (event.type == SDL_KEYDOWN) {
                switch (event.key.keysym.sym) {
                    case SDLK_SPACE:  // 空格暂停/继续
                        scene.paused = !scene.paused;
                        break;
                    case SDLK_g:       // G键显示/隐藏网格
                        scene.showGrid = !scene.showGrid;
                        break;
                    case SDLK_p:       // P键显示/隐藏粒子
                        scene.showParticles = !scene.showParticles;
                        break;
                    case SDLK_ESCAPE:  // ESC退出
                        running = 0;
                        break;
                    // 方向键控制障碍物
                    case SDLK_LEFT:
                        scene.obstacleX -= 0.05f;
                        break;
                    case SDLK_RIGHT:
                        scene.obstacleX += 0.05f;
                        break;
                    case SDLK_UP:
                        scene.obstacleY += 0.05f;
                        break;
                    case SDLK_DOWN:
                        scene.obstacleY -= 0.05f;
                        break;
                }
            }
        }

        // 模拟步骤
        if (!scene.paused) {
            flip_fluid_simulate(
                fluid,
                scene.dt,
                scene.gravity,
                scene.flipRatio,
                scene.numPressureIters,
                scene.numParticleIters,
                scene.overRelaxation,
                scene.compensateDrift,
                scene.separateParticles,
                scene.obstacleX,
                scene.obstacleY,
                scene.obstacleRadius,
                scene.obstacleVelX,
                scene.obstacleVelY
            );
            scene.frameNr++;
        }

        // 绘制
        SDL_SetRenderDrawColor(renderer, 0, 0, 0, 255);
        SDL_RenderClear(renderer);

        if (scene.showGrid) {
            draw_grid(renderer, fluid, cScale);
        }
        if (scene.showParticles) {
            draw_particles(renderer, fluid, cScale);
        }
        if (scene.showObstacle) {
            draw_obstacle(renderer, &scene, cScale);
        }

        SDL_RenderPresent(renderer);
        SDL_Delay(1);  // 控制帧率
    }

    // 资源释放
    flip_fluid_destroy(fluid);
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();

    return 0;
}
