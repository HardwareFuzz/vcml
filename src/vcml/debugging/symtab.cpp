/******************************************************************************
 *                                                                            *
 * Copyright (C) 2022 MachineWare GmbH                                        *
 * All Rights Reserved                                                        *
 *                                                                            *
 * This work is licensed under the terms described in the LICENSE file found  *
 * in the root directory of this source tree.                                 *
 *                                                                            *
 ******************************************************************************/

#include "vcml/debugging/symtab.h"

namespace vcml {
namespace debugging {

symbol::symbol():
    m_name(),
    m_kind(SYMKIND_UNKNOWN),
    m_endian(ENDIAN_UNKNOWN),
    m_size(0),
    m_virt(~0ull),
    m_phys(~0ull) {
}

symbol::symbol(const string& name, symkind kind, endianess endian, u64 sz,
               u64 virt_addr, u64 phys_addr):
    m_name(name),
    m_kind(kind),
    m_endian(endian),
    m_size(sz),
    m_virt(virt_addr),
    m_phys(phys_addr) {
}

symtab::symtab(const symtab& other):
    m_functions(other.m_functions),
    m_objects(other.m_objects),
    m_function_names(),
    m_object_names() {
    rebuild_name_maps();
}

symtab::symtab(symtab&& other) noexcept:
    m_functions(std::move(other.m_functions)),
    m_objects(std::move(other.m_objects)),
    m_function_names(std::move(other.m_function_names)),
    m_object_names(std::move(other.m_object_names)) {
}

symtab& symtab::operator=(const symtab& other) {
    if (this != &other) {
        symtab copy(other);
        *this = std::move(copy);
    }
    return *this;
}

symtab& symtab::operator=(symtab&& other) noexcept {
    if (this != &other) {
        m_function_names.clear();
        m_object_names.clear();
        m_functions = std::move(other.m_functions);
        m_objects = std::move(other.m_objects);
        m_function_names = std::move(other.m_function_names);
        m_object_names = std::move(other.m_object_names);
    }
    return *this;
}

void symtab::rebuild_name_maps() {
    m_function_names.clear();
    m_object_names.clear();
    for (const auto& func : m_functions)
        m_function_names[func.name()] = &func;
    for (const auto& obj : m_objects)
        m_object_names[obj.name()] = &obj;
}

void symtab::insert(const symbol& sym) {
    if (!sym.is_function() && !sym.is_object())
        VCML_ERROR("symbol '%s' has no known type", sym.name());

    if (sym.is_function())
        insert_function(sym);

    if (sym.is_object())
        insert_object(sym);
}

void symtab::remove(const symbol& sym) {
    if (!sym.is_function() && !sym.is_object())
        VCML_ERROR("symbol '%s' has no known type", sym.name());

    if (sym.is_function())
        remove_function(sym);

    if (sym.is_object())
        remove_object(sym);
}

void symtab::clear() {
    m_functions.clear();
    m_objects.clear();
    m_function_names.clear();
    m_object_names.clear();
}

const symbol* symtab::find_symbol(const string& name) const {
    const symbol* result = find_function(name);
    if (result != nullptr)
        return result;
    return find_object(name);
}

const symbol* symtab::find_symbol(u64 addr) const {
    const symbol* result = find_function(addr);
    if (result != nullptr)
        return result;
    return find_object(addr);
}

const symbol* symtab::find_function(const string& name) const {
    const auto it = m_function_names.find(name);
    return it != m_function_names.end() ? it->second : nullptr;
}

const symbol* symtab::find_function(u64 addr) const {
    if (m_functions.empty())
        return nullptr;
    if (addr < m_functions.begin()->virt_addr())
        return nullptr;

    symbol upper("", SYMKIND_FUNCTION, ENDIAN_LITTLE, 0, addr, addr);
    auto it = m_functions.upper_bound(upper);
    if (it == m_functions.begin())
        return nullptr;

    // find first that is not greater than addr
    --it;
    if (it->size() == 0 || it->memory().includes(addr))
        return &(*it);

    // fall back to any enclosing earlier sized symbol
    while (it != m_functions.begin()) {
        --it;
        if (it->size() > 0 && it->memory().includes(addr))
            return &(*it);
    }

    return nullptr;
}

const symbol* symtab::find_object(const string& name) const {
    const auto it = m_object_names.find(name);
    return it != m_object_names.end() ? it->second : nullptr;
}

const symbol* symtab::find_object(u64 addr) const {
    if (m_objects.empty())
        return nullptr;
    if (addr < m_objects.begin()->virt_addr())
        return nullptr;

    symbol upper("", SYMKIND_OBJECT, ENDIAN_LITTLE, 0, addr, addr);
    auto it = m_objects.upper_bound(upper);
    if (it == m_objects.begin())
        return nullptr;

    // find first that is not greater than addr
    --it;
    if (it->size() == 0 || it->memory().includes(addr))
        return &(*it);

    // fall back to any enclosing earlier sized symbol
    while (it != m_objects.begin()) {
        --it;
        if (it->size() > 0 && it->memory().includes(addr))
            return &(*it);
    }

    return nullptr;
}

void symtab::merge(const symtab& other) {
    for (const auto& func : other.m_functions)
        insert_function(func);
    for (const auto& obj : other.m_objects)
        insert_object(obj);
}

u64 symtab::load_elf(const string& filename, u64 offset) {
    if (!mwr::file_exists(filename))
        return 0;

    mwr::elf reader(filename);
    endianess endian = reader.is_big_endian() ? ENDIAN_BIG : ENDIAN_LITTLE;

    for (const auto& symbol : reader.symbols()) {
        switch (symbol.kind) {
        case mwr::elf::KIND_OBJECT:
        case mwr::elf::KIND_COMMON:
        case mwr::elf::KIND_TLS:
            insert({ symbol.name, SYMKIND_OBJECT, endian, symbol.size,
                     symbol.virt + offset, symbol.phys + offset });
            break;

        case mwr::elf::KIND_FUNC:
            insert({ symbol.name, SYMKIND_FUNCTION, endian, symbol.size,
                     symbol.virt + offset, symbol.phys + offset });
            break;

        case mwr::elf::KIND_UNKNOWN:
            if (!starts_with(symbol.name, "$") &&
                !starts_with(symbol.name, ".")) {
                for (const auto& seg : reader.segments()) {
                    if (symbol.virt >= seg.virt &&
                        symbol.virt < seg.virt + seg.size) {
                        auto kind = seg.x ? SYMKIND_FUNCTION : SYMKIND_OBJECT;
                        insert({ symbol.name, kind, endian, symbol.size,
                                 symbol.virt + offset, symbol.phys + offset });
                        break;
                    }
                }
            }
            break;

        case mwr::elf::KIND_NONE:
        default:
            break;
        }
    }

    return reader.symbols().size();
}

void symtab::insert_function(const symbol& sym) {
    auto insert = m_functions.insert(sym);
    if (insert.second)
        m_function_names[sym.name()] = &(*insert.first);
}

void symtab::insert_object(const symbol& sym) {
    auto insert = m_objects.insert(sym);
    if (insert.second)
        m_object_names[sym.name()] = &(*insert.first);
}

void symtab::remove_function(const symbol& sym) {
    auto it = m_functions.find(sym);
    if (it == m_functions.end())
        return;

    string name = it->name();
    const symbol* ptr = &(*it);
    m_functions.erase(it);

    auto func = m_function_names.find(name);
    if (func != m_function_names.end() && func->second == ptr) {
        m_function_names.erase(func);
        for (const auto& other : m_functions) {
            if (name == other.name()) {
                m_function_names[name] = &other;
                break;
            }
        }
    }
}

void symtab::remove_object(const symbol& sym) {
    auto it = m_objects.find(sym);
    if (it == m_objects.end())
        return;

    string name = it->name();
    const symbol* ptr = &(*it);
    m_objects.erase(it);

    auto obj = m_object_names.find(name);
    if (obj != m_object_names.end() && obj->second == ptr) {
        m_object_names.erase(obj);
        for (const auto& other : m_objects) {
            if (name == other.name()) {
                m_object_names[name] = &other;
                break;
            }
        }
    }
}

} // namespace debugging
} // namespace vcml
