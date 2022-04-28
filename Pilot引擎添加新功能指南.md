# A. 前言

参考运行时架构文档，确定新功能应该属于引擎的哪一层。

比如要优化json数据加载太慢的问题，则需要工具层加入资产序列化工具，将原始资产转换为二进制资产；资源层加入对应的从二进制资产加载以及反序列化构建对应数据对象功能。

功能层以下的新功能与通常的软件开发类似，开发流程不再赘述。

接下来将详细按流程说明如何为Pilot引擎加入新的组件。

# B. 组件资产数据
## 1. 定义数据结构

组件数据结构是一个复合结构，代码中直接对应C++中的类/结构体。Pilot引擎中使用元数据系统 `meta` 的序列化/反序列化功能 `serializer` 实现数据的保存/读取。目前，序列化后的数据为JSON格式，因此元数据系统支持C++语言以下数据：
* `bool`
* `char`
* `int`
* `unsigned int`
* `float`
* `double`
* `std::string`
* `std::vector`
* `struct`
* `class`
* `T*` (pointer)

定义Pilot资产数据结构声明的头文件都需要包含元数据系统头文件`runtime/core/meta/reflection/reflection.h`。

Pilot资产数据结构类使用元数据系统相关宏提供对应的序列化、反序列化、反射功能。包括：
* `REFLECTION_TYPE`
* `CLASS` 
* `REFLECTION_BODY`
* `META`

这些宏具体实现原理以后会在元数据系统相关文档中解释。

`REFLECTION_TYPE` 和 `REFLECTION_BODY` 宏参数使用类名添加到对应位置即可。

`CLASS`宏代替`class`关键字，原本的，逗号后面的参数表示哪些属性需要反射，其中：
* `Fileds` 表示该类需要反射除黑名单的所有属性。
* `WhiteListFields` 表示该类需要反射白名单指定的属性。

`META`宏加在属性上方，括号中的参数表示该属性在反射时如何处理，其中：
* `Enable` 表示将该属性加入白名单。
* `Disable` 表示将该属性加入黑名单。

数据结构定义直接编写class，可参考 `resource/res_type`下其他数据结构定义。下面以物理碰撞组件的 `rigid_body.h` 为例说明。

文件：`rigid_body.h`
``` cpp
#pragma once

#include "runtime/resource/res_type/data/basic_shape.h"

#include "runtime/core/math/axis_aligned.h"
#include "runtime/core/math/transform.h"
#include "runtime/core/meta/reflection/reflection.h"

namespace Pilot
{
    enum class RigidBodyShapeType : unsigned char
    {
        box,
        sphere,
        capsule,
        invalid
    };

    REFLECTION_TYPE(RigidBodyShape)
    CLASS(RigidBodyShape, WhiteListFields) // 仅反射白名单中的属性
    {
        REFLECTION_BODY(RigidBodyShape);

    public:
        Transform          m_global_transform;
        AxisAlignedBox     m_bounding_box;
        // 不支持枚举，不反射
        RigidBodyShapeType m_type {RigidBodyShapeType::invalid};

        META(Enable) // 属性加入反射白名单
        Transform m_local_transform;
        META(Enable) // 属性加入反射白名单
        Reflection::ReflectionPtr<Geometry> m_geometry; // 反射指针

        // 防止内存泄漏
        ~RigidBodyShape() { PILOT_REFLECTION_DELETE(m_geometry); }
    };

    REFLECTION_TYPE(RigidBodyComponentRes)
    CLASS(RigidBodyComponentRes, Fields) // 反射所有属性
    {
        REFLECTION_BODY(RigidBodyComponentRes);

    public:
        std::vector<RigidBodyShape> m_shapes;
        float                       m_inverse_mass;
        int                         m_actor_type;
    };
} // namespace Pilot
```

文件：`basic_shape.h`
``` cpp
#pragma once
#include "runtime/core/math/vector3.h"
#include "runtime/core/meta/reflection/reflection.h"

namespace Pilot
{
    REFLECTION_TYPE(Geometry)
    CLASS(Geometry, Fields)
    {
        REFLECTION_BODY(Geometry);

    public:
        virtual ~Geometry() {}
    };

    REFLECTION_TYPE(Box)
    CLASS(Box : public Geometry, Fields) // 子类定义
    {
        REFLECTION_BODY(Box);

    public:
        ~Box() override {}

        Vector3 m_half_extents {0.5f, 0.5f, 0.5f};
    };

    REFLECTION_TYPE(Sphere)
    CLASS(Sphere : public Geometry, Fields) // 子类定义
    {
        REFLECTION_BODY(Sphere);

    public:
        ~Sphere() override {}
        float m_radius {0.5f};
    };

    REFLECTION_TYPE(Capsule)
    CLASS(Capsule : public Geometry, Fields) // 子类定义
    {
        REFLECTION_BODY(Capsule);

    public:
        ~Capsule() override {}
        float m_radius {0.3f};
        float m_half_height {0.7f};
    };
} // namespace Pilot
```

`RigidBodyComponentRes` 是 `RigidBodyComponent` 对应的核心数据结构。使用了 `Fields` 参数表示反射该类的所有属性。其中 `m_shapes` 是 `RigidBodyShape` 类型的数组。

`RigidBodyShape` 类型既作为资产数据结构，同时也作为运行时数据结构。因此，`RigidBodyShape` 除了作为数据的局部变换 `m_local_transform` 和碰撞几何形状 `m_geometry`两个属性之外，还有运行时的全局变换 `m_global_transform`、轴对齐包围盒 `m_bounding_box` 和形状类型的枚举类型 `m_type`。因此使用了 `WhiteListFields` 参数表示仅反射该类白名单中的属性。`META(Enable)` 将 `m_local_transform` 和 `m_geometry` 加入白名单。理论上形状类型的枚举类型 `m_type` 也应属于资产数据，但是因为目前元数据系统不支持枚举类型，只能在运行时中读取数据时设置。

碰撞几何形状 `m_geometry` 使用了反射指针 `Reflection::ReflectionPtr`，因为从 `rigid_body.h` 包含的 `basic_shape.h`中可以看出碰撞几何形状支持方盒、球体、胶囊体多种类型，这里需要 `Geometry` 的基类指针实现数据上的多态。`Box`、`Sphere`、`Capsule` 类展示了将子类的定义和元数据宏结合。

注意：反射指针`Reflection::ReflectionPtr`在 `new`/`delete` 时使用专用的宏`PILOT_REFLECTION_NEW`/`PILOT_REFLECTION_DELETE`。目前在serilizer读取数据时会自动调用`PILOT_REFLECTION_NEW`，使用反射指针的资产数据结构需要在析构函数中自行调用`PILOT_REFLECTION_DELETE`避免内存泄漏。

## 2. “生产”资产数据
### a. 资产数据的组织
资产数据在 `engine/asset` 目录中，新加的资产可以参考现有资产的目录组织添加。当前目录结构如下：
* `asset` 资产根目录
  * `global` 全局资产，目前仅有全局渲染资产
  * `level` 关卡
  * `objects` GO
    * `_textures` 通用GO材质使用的贴图
    * `basic` 基本形状模型
    * `character` 机器人角色
      * `components` 机器人角色的组件
    * `environment` 环境场景物体
      * `_textures` 环境场景物体材质使用的贴图
      * `fence` 场景最外圈围墙
        * `components` 围墙物体的组件
      * `floor` 地板
        * `components` 地板物体的组件
      * ...
  * `texture` 不属于GO的纹理贴图
    * `default` 默认GO材质贴图
    * `global` 渲染全局使用的贴图（如BRDF积分贴图）
    * `lut` 色彩渐变查找表贴图
    * `sky` 天空盒贴图
  * `world` 世界

对于每个GO，对应的组件文件都在该GO分类文件夹下的 `components` 文件夹中，并按照组件类型分文件夹组织。由于GO上的组件定义通过文件路径引用，为了区分各组件类型，组件数据文件需要搭配配对应的组件说明文件。

如场景中墙体的GO资产文件 `asset\objects\environment\wall\wall.object.json` 中的物理碰撞组件，`asset/objects/environment/wall/components/rigid_body/wall.rigid_body.component.json`就是组件说明文件。`type_name` 为组件资产对应的组件运行时数据结构类型名，如 `*.rigid_body.component.json` 对应的组件运行时数据结构为 `RigidBodyComponent`。`component` 为实际的组件资产文件路径。

文件：`wall.rigid_body.component.json`
``` json
{
  "type_name": "RigidBodyComponent",
  "component": "asset/objects/environment/wall/components/rigid_body/wall.rigid_body.json"
}
```

注意：资产中引用其他资产文件时，使用从 `asset` 目录开始的相对路径。

### b. 填充资产数据
目前，Pilot还没有资源调节管线，因此需要手动填充资产数据。数据格式为标准JSON格式。

下面继续以上文中物理碰撞组件为例，讲解组件资产中的数据组织。
文件：`asset\objects\environment\wall\components\rigid_body\wall.rigid_body.json`
``` json
{
  "shapes": [
    {
      "local_transform": {
        "position" : {
          "x": 0,
          "y": 0,
          "z": 3.5
        },
        "rotate": {},
        "scale": {
          "x": 1,
          "y": 1,
          "z": 1
        }
      },
      "geometry": {
        "$context":{
          "half_extents": {
            "x": 0.15,
            "y": 5,
            "z": 3.5
          }
        },
        "$typeName": "Box"
      }
    }
  ],
  "inverse_mass": 0,
  "actor_type": 1
}
```

## 3. 访问资产数据


# C. 组件在引擎中注册


# D. 组件tick逻辑
访问其他component
Editor逻辑
帧buffer