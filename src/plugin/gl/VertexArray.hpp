/*
 * Copyright (c) 2026 何昊阳(He Haoyang) <hehaoyang1124@outlook.com>
 * Licensed under MIT License
 *
 * VertexArray — OpenGL vertex array wrapper.
 */

#pragma once

#include "GlResource.hpp"
#include "VertexLayout.hpp"

namespace blgz {
    class VertexArray {
    public:
        VertexArray() = default;

        static VertexArray create();

        void bind() const;

        static void unbind();

        void set_layout(const AttributeLayout &layout) const;

        void draw(GLenum mode,
                  GLint first,
                  GLsizei count) const;

        void draw_instanced(GLenum mode,
                            GLint first,
                            GLsizei count_vertices,
                            GLsizei instance_count) const;

        explicit operator GLuint() const;

        explicit operator bool() const;

    private:
        explicit VertexArray(GlVertexArray h);

        GlVertexArray handle_;
    };
} // namespace blgz