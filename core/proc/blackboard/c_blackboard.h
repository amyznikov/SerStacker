/*
 * c_blackboard.h
 *
 *  Created on: Dec 16, 2026
 *      Author: amyznikov
 */

#pragma once
#ifndef __c_blackboard_h__
#define __c_blackboard_h__

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <typeindex>
#include <unordered_map>
#include <utility>

struct c_blackboard_meta
{
  std::string schema;      // e.g. "ca_uv_offsets_v1"
  std::string source;      // e.g. "align_color_channels"
  std::string description; // optional human-readable note
  uint64_t revision = 0;   // assigned automatically on put()

  c_blackboard_meta(const std::string & _schema, const std::string & _source,
      const std::string & _description = "") :
      schema(_schema), source(_source), description(_description)
  {
  }

protected:
  friend class c_blackboard;
  c_blackboard_meta() = default;
};

class c_blackboard
{
public:
  typedef c_blackboard this_class;
  typedef std::function<void(const std::string & key, uint64_t revision)> change_callback;

  struct entry
  {
    std::type_index type = typeid(void);
    std::shared_ptr<const void> data;
    c_blackboard_meta meta;

    entry() = default;
    entry(const std::type_index & _type, const std::shared_ptr<const void> & _data,
        const c_blackboard_meta & _meta) :
      type(_type), data(_data), meta(_meta)
    {
    }

    template<class T>
    std::shared_ptr<const T> as() const {
      return type == std::type_index(typeid(T)) ? std::static_pointer_cast<const T>(data) : nullptr;
    }
  };

  typedef std::unordered_map<std::string, entry> entry_map;

  c_blackboard() = default;
  c_blackboard(const this_class &) = delete;
  this_class & operator = (const this_class &) = delete;

  // Exclusive and shared lock interface (compatible with std::scoped_lock / std::shared_lock)
  void lock() const
  {
    _mtx.lock();
  }

  void unlock() const
  {
    _mtx.unlock();
  }

  void lock_shared() const
  {
    _mtx.lock_shared();
  }

  void unlock_shared() const
  {
    _mtx.unlock_shared();
  }

  // Caller must hold lock_shared() or lock() while inspecting the map
  const entry_map & entries() const
  {
    return _entries;
  }

  uint64_t revision() const
  {
    return _revision.load();
  }

  void set_change_callback(const change_callback & cb)
  {
    std::unique_lock<std::shared_mutex> lock(_mtx);
    _on_change = std::move(cb);
  }

  template<class T>
  uint64_t put(const std::string & key, const std::shared_ptr<const T> & value, const c_blackboard_meta & meta)
  {
    uint64_t rev = 0;
    change_callback cb;
    entry next(std::type_index(typeid(T)), value, meta);

    if ( true ) {
      std::unique_lock<std::shared_mutex> lock(_mtx);
      next.meta.revision = rev = ++_revision;
      std::swap(_entries.try_emplace(key, std::move(next)).first->second, next);
      cb = _on_change;
    }

    if ( cb ) {
      cb(key, rev);
    }

    return rev;
  }

  template<class T>
  uint64_t emplace(const std::string & key, T && value,
      const c_blackboard_meta & meta = c_blackboard_meta())
  {
    using ValueType = std::decay_t<T>;
    return put<ValueType>(key, std::make_shared<const ValueType>(std::forward<T>(value)),
        std::move(meta));
  }

  template<class T>
  bool get(const std::string & key, std::shared_ptr<const T> & out,
      c_blackboard_meta * out_meta = nullptr,
      const std::string & expected_schema = std::string()) const
  {
    std::shared_lock<std::shared_mutex> lock(_mtx);

    const auto it = _entries.find(key);
    if ( it == _entries.end() ) {
      return false;
    }

    const entry & e = it->second;
    if ( e.type != std::type_index(typeid(T)) ) {
      return false;
    }

    if ( !expected_schema.empty() && e.meta.schema != expected_schema ) {
      return false;
    }

    out = std::static_pointer_cast<const T>(e.data);
    if ( out_meta ) {
      *out_meta = e.meta;
    }

    return true;
  }

  bool inspect(const std::string & key, c_blackboard_meta & out_meta,
      std::type_index * out_type = nullptr) const
  {
    std::shared_lock<std::shared_mutex> lock(_mtx);

    const auto it = _entries.find(key);
    if ( it == _entries.end() ) {
      return false;
    }

    out_meta = it->second.meta;
    if ( out_type ) {
      *out_type = it->second.type;
    }

    return true;
  }

  bool contains(const std::string & key) const
  {
    std::shared_lock<std::shared_mutex> lock(_mtx);
    return _entries.find(key) != _entries.end();
  }

  bool remove(const std::string & key)
  {
    bool erased = false;
    uint64_t rev = 0;
    change_callback cb;
    entry_map::node_type node;

    if ( true ) {
      std::unique_lock<std::shared_mutex> lock(_mtx);
      if ( (node = _entries.extract(key)) ) {
        erased = true;
        rev = ++_revision;
        cb = _on_change;
      }
    }

    if ( erased && cb ) {
      cb(key, rev);
    }

    return erased;
  }

  void clear()
  {
    uint64_t rev = 0;
    change_callback cb;
    entry_map old_entries;

    if ( true ) {
      std::unique_lock<std::shared_mutex> lock(_mtx);
      if ( _entries.empty() ) {
        return;
      }
      old_entries.swap(_entries);
      rev = ++_revision;
      cb = _on_change;
    }

    if ( cb ) {
      cb(std::string(), rev);
    }
  }

  static c_blackboard * instance()
  {
    static c_blackboard _instance;
    return &_instance;
  }

protected:
  mutable std::shared_mutex _mtx;
  entry_map _entries;
  change_callback _on_change;
  std::atomic<uint64_t> _revision{0};
};

#endif /* __c_blackboard_h__ */
