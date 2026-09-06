/*
 * Copyright (c) 2026 何昊阳(He Haoyang) <hehaoyang1124@outlook.com>
 * Licensed under MIT License
 *
 * VertexLayout — vertex/instance attribute layout.
 */

#include "VertexLayout.hpp"

namespace blgz {
    template<GLenum Type>
    inline constexpr bool always_false = false;

    template<GLenum Type>
    constexpr size_t AttributeLayout::gl_type_size() {
        // clang-format off
        if      constexpr (Type == GL_BYTE)           return sizeof(GLbyte);
        else if constexpr (Type == GL_SHORT)          return sizeof(GLshort);
        else if constexpr (Type == GL_INT)            return sizeof(GLint);
        else if constexpr (Type == GL_FLOAT)          return sizeof(GLfloat);
        else if constexpr (Type == GL_DOUBLE)         return sizeof(GLdouble);
        else if constexpr (Type == GL_UNSIGNED_BYTE)  return sizeof(GLubyte);
        else if constexpr (Type == GL_UNSIGNED_SHORT) return sizeof(GLushort);
        else if constexpr (Type == GL_UNSIGNED_INT)   return sizeof(GLuint);
        else if constexpr (Type == GL_HALF_FLOAT)     return sizeof(GLhalf);
        else {
            static_assert(always_false<Type>, "unsupported vertex attribute type");
            return 0;
        }
        // clang-format on
    }

    template<GLenum Type>
    void AttributeLayout::add(const GLint size) {
        attributes_.push_back({
            .location = current_location_,
            .size = size,
            .type = Type,
            .offset = current_offset_,
        });
        ++current_location_;
        current_offset_ += static_cast<size_t>(size) * gl_type_size<Type>();
    }
    template void AttributeLayout::add<GL_FLOAT>(GLint);
    // template void AttributeLayout::add<GL_BYTE>          (GLint);
    // template void AttributeLayout::add<GL_SHORT>         (GLint);
    // template void AttributeLayout::add<GL_INT>           (GLint);
    // template void AttributeLayout::add<GL_DOUBLE>        (GLint);
    // template void AttributeLayout::add<GL_UNSIGNED_BYTE> (GLint);
    // template void AttributeLayout::add<GL_UNSIGNED_SHORT>(GLint);
    // template void AttributeLayout::add<GL_UNSIGNED_INT>  (GLint);
    // template void AttributeLayout::add<GL_HALF_FLOAT>    (GLint);

    VertexLayout::VertexLayout()
        : AttributeLayout(0) {
    }

    InstanceLayout::InstanceLayout(const GLuint base_location)
        : AttributeLayout(1, base_location) {
    }

} // namespace blgz