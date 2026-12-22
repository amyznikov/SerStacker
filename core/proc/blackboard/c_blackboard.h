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

  c_blackboard_meta() = default;
  c_blackboard_meta(const std::string & _schema, const std::string & _source,
      const std::string & _description = "") :
      schema(_schema), source(_source), description(_description)
  {
  }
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
  uint64_t put(const std::shared_ptr<T> & value, const std::string & key,
      const std::string & schema,
      const std::string & source,
      const std::string & description = "")
  {
    if ( key.empty() || schema.empty() ) {
      return 0;
    }

    uint64_t rev = 0;
    change_callback cb;

    entry next(std::type_index(typeid(T)), value,
        c_blackboard_meta(schema, source, description));

    if ( true ) {
      std::unique_lock<std::shared_mutex> lock(_mtx);
      next.meta.revision = rev = ++_revision;
      auto [it, inserted] = _entries.try_emplace(key, std::move(next));
      if ( !inserted ) {
        std::swap(it->second, next);
      }
      cb = _on_change;
    }

    if ( cb ) {
      cb(key, rev);
    }

    return rev;
  }

  template<class T>
  bool fetch(std::shared_ptr<const T> & data, const std::string & key, uint64_t & revision,
      const std::string & expected_schema = std::string(),
      bool * out_updated = nullptr) const
  {
    if ( out_updated ) {
      *out_updated = false;
    }

    std::shared_ptr<const T> old;
    bool ok = false;

    if ( true ) {
      std::shared_lock<std::shared_mutex> lock(_mtx);
      const auto it = _entries.find(key);

      if ( it == _entries.end() ||
          (!expected_schema.empty() && it->second.meta.schema != expected_schema) ) {
        old = std::move(data);
        revision = 0;
      }
      else if ( data && revision != 0 && it->second.meta.revision == revision ) {
        ok = true;
      }
      else if ( std::shared_ptr<const T> fresh = it->second.as<T>() ) {
        old = std::move(data);
        data = std::move(fresh);
        revision = it->second.meta.revision;
        if ( out_updated ) {
          *out_updated = true;
        }
        ok = true;
      }
      else {
        old = std::move(data);
        revision = 0;
      }
    }

    return ok;
  }

  bool erase(const std::string & key)
  {
    if ( key.empty() ) {
      return false;
    }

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

  static this_class* instance(bool force_create = true)
  {
    static std::atomic<this_class*> _instance { nullptr };
    this_class * obj = _instance.load(std::memory_order_acquire);
    if( !obj && force_create ) {
      static const int init = []() {
        _instance.store(new this_class(), std::memory_order_release);
        return 0;
      }();
      (void) init;
      obj = _instance.load(std::memory_order_acquire);
    }
    return obj;
  }

  template<class T>
  static uint64_t push(const std::shared_ptr<T> & data, const std::string & key,
      const std::string & schema,
      const std::string & source,
      const std::string & description = std::string())
  {
    return instance()->put<T>(data, key, schema, source, description);
  }

  template<class T>
  static bool pull(std::shared_ptr<const T> & data, const std::string & key, uint64_t & revision,
      const std::string & expected_schema = std::string(),
      bool * out_updated = nullptr)
  {
    this_class * obj = this_class::instance(false);
    return obj ? obj->fetch<T>(data, key, revision, expected_schema, out_updated) : false;
  }

  static bool remove(const std::string & key)
  {
    this_class * obj = this_class::instance(false);
    return obj ? obj->erase(key) : false;
  }

  static void clear_all()
  {
    this_class * obj = this_class::instance(false);
    if ( obj ) {
      obj->clear();
    }
  }

protected:
  mutable std::shared_mutex _mtx;
  entry_map _entries;
  change_callback _on_change;
  std::atomic<uint64_t> _revision{0};
};





#endif /* __c_blackboard_h__ */
